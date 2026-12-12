"""One experiment, end to end: bring everything up, run the laps, record, write metadata, tear down.

Order (docs/PRD.md "Runtime flow"):
  zenohd (host) -> Isaac Sim app (host) -> docker compose (AnyTraverse, Nav2, Foxglove bridge) -> load world,
  spawn robot, play -> host helpers (robot_state_publisher, map->odom, JPEG republishers) -> wait for Nav2 +
  AnyTraverse -> Foxglove instructions -> rosbag -> laps -> metadata -> teardown (always, also on Ctrl+C).

A lap: wait prestart_wait_s, NavigateToPose(goal), monitor (goal reached / timeout / stuck / flipped), then
cancel, stop, teleport to start, clear both costmaps. AnyTraverse is never restarted, so its scene history
carries over between laps.
"""

from __future__ import annotations

import datetime as dt
import json
import math
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from anytraverse_msgs.msg import State
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from . import records
from .config import Cell, Params, run_name, slug
from .sim import SimClient
from .world import Pose2D, Robot, World, repo_root, yaw_to_quat

COMPOSE = ["docker", "compose", "-f", "docker/compose.sim.yaml"]
SERVICES = ["anytraverse", "navigation", "foxglove"]
NAV2_RETRY_S = 2.0  # sim seconds between a failed NavigateToPose and the next attempt


def log(msg: str) -> None:
    print(f"\033[1;36m[eval]\033[0m {msg}", flush=True)


def port_open(port: int) -> bool:
    with socket.socket() as s:
        s.settimeout(0.5)
        return s.connect_ex(("127.0.0.1", port)) == 0


def git_sha(path: Path) -> str:
    r = subprocess.run(["git", "-C", str(path), "rev-parse", "--short", "HEAD"], capture_output=True, text=True)
    return r.stdout.strip() or "unknown"


@dataclass
class Lap:
    """Result of one start -> goal attempt."""

    index: int
    result: str = "running"         # success | timeout | stuck | flipped | aborted
    sim_time_s: float = 0.0
    wall_time_s: float = 0.0
    path_length_m: float = 0.0
    final_goal_dist_m: float = float("nan")
    hoc_requests: int = 0           # rising edges of AnyTraverse State.status.hoc_req
    human_calls: list[dict] = field(default_factory=list)   # prompts sent from the Foxglove HOC panel
    nav2_goal_retries: int = 0


class Processes:
    """Background processes of a run; stop() tears all of them down (reverse order), idempotent."""

    def __init__(self, log_dir: Path) -> None:
        self.log_dir = log_dir
        self.procs: list[tuple[str, subprocess.Popen]] = []
        self.compose_env: dict[str, str] | None = None

    def start(self, name: str, cmd: list[str], env: dict | None = None) -> subprocess.Popen:
        f = open(self.log_dir / f"{name}.log", "w")
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, cwd=repo_root(), env=env,
                             start_new_session=True)
        self.procs.append((name, p))
        return p

    def compose_up(self, env: dict[str, str]) -> None:
        self.compose_env = env
        with open(self.log_dir / "compose.log", "a") as f:
            subprocess.run(COMPOSE + ["up", "-d", "--no-build", *SERVICES], env=env, cwd=repo_root(),
                           stdout=f, stderr=subprocess.STDOUT, check=True)
        self.start("containers", COMPOSE + ["logs", "-f", "--no-color"], env=env)

    def stop(self) -> None:
        for name, p in reversed(self.procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                    p.wait(timeout=20)
                except (subprocess.TimeoutExpired, ProcessLookupError):
                    try:
                        os.killpg(p.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
        self.procs.clear()
        if self.compose_env is not None:
            with open(self.log_dir / "compose.log", "a") as f:
                subprocess.run(COMPOSE + ["down", "--timeout", "10"], env=self.compose_env, cwd=repo_root(),
                               stdout=f, stderr=subprocess.STDOUT)
            self.compose_env = None


class EvalNode:
    """ROS side of the orchestrator: Nav2 goal, costmap clearing, TF pose, HOC counting, /eval/events."""

    def __init__(self, robot: str) -> None:
        self.node = rclpy.create_node("eval_orchestrator",
                                      parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.robot = robot
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self.node, spin_thread=False)
        self.nav = ActionClient(self.node, NavigateToPose, "navigate_to_pose")
        self.clear = [self.node.create_client(ClearEntireCostmap, s) for s in
                      ("/global_costmap/clear_entirely_global_costmap",
                       "/local_costmap/clear_entirely_local_costmap")]
        self.events = self.node.create_publisher(String, "/eval/events", 10)
        self.cmd = self.node.create_publisher(Twist, f"/{robot}/cmd_vel", 10)
        self.lock = threading.Lock()
        self.hoc_req = False
        self.hoc_edges = 0
        self.human_calls: list[dict] = []
        self.trav_maps = 0
        self.node.create_subscription(State, "/state", self._on_state, 10)
        self.node.create_subscription(String, "/human_call/log", self._on_human_call, 10)
        self.node.create_subscription(Image, "/trav_map", self._on_trav_map, 1)
        self.executor = MultiThreadedExecutor(num_threads=2)
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    # -------------------------------------------------- subscriptions
    def _on_state(self, msg: State) -> None:
        with self.lock:
            if msg.status.hoc_req and not self.hoc_req:
                self.hoc_edges += 1
            self.hoc_req = bool(msg.status.hoc_req)

    def _on_human_call(self, msg: String) -> None:
        with self.lock:
            self.human_calls.append({"sim_time_s": round(self.now(), 2), "prompt": msg.data})

    def _on_trav_map(self, _: Image) -> None:
        self.trav_maps += 1

    # -------------------------------------------------- helpers
    def now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def event(self, kind: str, **data: object) -> None:
        self.events.publish(String(data=json.dumps({"event": kind, "sim_time_s": round(self.now(), 3), **data})))

    def pose(self) -> tuple[float, float, float, float] | None:
        """(x, y, roll, pitch) of base_link in map, or None if TF is not there yet."""
        try:
            t = self.tf.lookup_transform("map", "base_link", Time())
        except Exception:
            return None
        q = t.transform.rotation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        return t.transform.translation.x, t.transform.translation.y, roll, pitch

    def wait(self, what: str, cond, timeout: float, poll: float = 0.5) -> None:
        t0 = time.time()
        while not cond():
            if time.time() - t0 > timeout:
                raise TimeoutError(f"timed out after {timeout:.0f} s waiting for {what}")
            time.sleep(poll)

    def sleep_sim(self, seconds: float) -> None:
        t0 = self.now()
        while self.now() - t0 < seconds:
            time.sleep(0.1)

    def stop_robot(self, seconds: float = 1.0) -> None:
        t0 = time.time()
        while time.time() - t0 < seconds:
            self.cmd.publish(Twist())
            time.sleep(0.05)

    def clear_costmaps(self) -> None:
        for c in self.clear:
            if c.wait_for_service(timeout_sec=10.0):
                fut = c.call_async(ClearEntireCostmap.Request())
                self.wait(c.srv_name, fut.done, 20.0, 0.05)

    def send_goal(self, goal: Pose2D):
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = "map"
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal.x, goal.y
        qx, qy, qz, qw = yaw_to_quat(goal.yaw)
        o = msg.pose.pose.orientation
        o.x, o.y, o.z, o.w = qx, qy, qz, qw
        fut = self.nav.send_goal_async(msg)
        self.wait("Nav2 to accept the goal", fut.done, 30.0, 0.05)
        handle = fut.result()
        if not handle.accepted:
            raise RuntimeError("Nav2 rejected the goal")
        return handle, handle.get_result_async()

    def destroy(self) -> None:
        self.executor.shutdown()
        self.node.destroy_node()


class Runner:
    """Runs one grid cell for one evaluator."""

    def __init__(self, params: Params, cell: Cell, user: str, isaac_path: str, bag_profile: str | None = None) -> None:
        self.p, self.cell, self.user, self.isaac_path = params, cell, user, isaac_path
        self.bag_profile = bag_profile or params.bag.get("profile", "lite")
        self.world, self.robot = World(cell.world), Robot(cell.robot)
        self.start, self.goal = self.world.point(cell.start), self.world.point(cell.goal)
        self.started = dt.datetime.now().astimezone()
        self.run_id = run_name(user, cell.world, cell.robot, self.started)
        self.bag_dir = repo_root() / "data" / "bags" / self.run_id
        self.log_dir = repo_root() / "data" / "logs" / self.run_id
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.procs = Processes(self.log_dir)
        self.laps: list[Lap] = []
        self.status = records.ABORTED
        self.error = ""

    # -------------------------------------------------- bring-up
    def bring_up(self) -> EvalNode:
        r, w = self.robot.name, self.world
        if not port_open(7447):
            log("starting Zenoh router")
            self.procs.start("zenohd", ["ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"])
            time.sleep(2.0)
        log("starting Isaac Sim (headless) ...")
        env = dict(os.environ, isaac_sim_package_path=self.isaac_path)
        sim = self.p.sim
        self.procs.start("isaac", ["tools/run_isaac.sh", "isaac/eval_app.py",
                                   "--physics-hz", str(sim["physics_hz"]), "--render-hz", str(sim["render_hz"]),
                                   "--follow-res", str(sim["follow_cam_res"])], env=env)
        cfg = repo_root() / "external" / "anytraverse-ros-containerized" / "config" / "sim" / r
        compose_env = dict(os.environ, CONFIG_DIR=str(cfg), INIT_PROMPT=self.cell.init_prompt,
                           ROBOTS_DIR=str(repo_root() / "assets" / "robots"))
        log("starting AnyTraverse, Nav2 and the Foxglove bridge (docker compose)")
        self.procs.compose_up(compose_env)

        rclpy.init()
        sim_node = rclpy.create_node("eval_sim_client")
        self.sim = SimClient(sim_node)
        self.sim.wait_ready()
        log(f"loading world {w.name} ...")
        self.sim.load_world(w)
        self.sim.spawn_robot(self.robot, w, self.start)
        self.sim.play()
        z = w.spawn_height(self.start, self.robot)
        self.procs.start("sim_support", [
            "ros2", "launch", "anytraverse_sim_eval", "sim_support.launch.py", f"robot:={r}",
            f"urdf:={self.robot.urdf}", f"x:={self.start.x}", f"y:={self.start.y}", f"z:={z}",
            f"yaw:={self.start.yaw}"])
        ev = EvalNode(r)
        log("waiting for TF map -> base_link, Nav2 and AnyTraverse (first run downloads the model weights) ...")
        ev.wait("TF map -> base_link", lambda: ev.pose() is not None, 300)
        ev.wait("Nav2 navigate_to_pose", lambda: ev.nav.wait_for_server(timeout_sec=1.0), 300)
        ev.wait("AnyTraverse /trav_map", lambda: ev.trav_maps > 0, 1800)
        return ev

    def foxglove_prompt(self) -> None:
        cfg = repo_root() / "external" / "anytraverse-ros-containerized" / "config" / "sim" / self.robot.name
        layout, panel = cfg / "foxglove_layout.json", repo_root() / "foxglove" / "anytraverse-hoc-panel.foxe"
        print(f"""
\033[1m Open Foxglove\033[0m  (https://app.foxglove.dev or the desktop app)
   1. Open connection -> Foxglove WebSocket -> ws://localhost:8765
   2. Layout -> Import from file:  {layout}
   3. Once only: install the HOC panel extension (drag & drop / double-click):  {panel}
 Use the HOC panel to answer AnyTraverse's operator calls: "Send HOC" sends your prompt, "OK" sends "ok".
""")
        input("Press Enter to start recording and run the laps ... ")

    def start_bag(self) -> None:
        self.bag_dir.parent.mkdir(parents=True, exist_ok=True)
        self.procs.start("rosbag", [
            "ros2", "bag", "record", "-o", str(self.bag_dir), "--storage", "mcap",
            "--storage-preset-profile", "zstd_fast", "--use-sim-time", *self.p.bag_topics(self.robot.name, self.bag_profile)])
        log(f"recording -> {self.bag_dir}")

    # -------------------------------------------------- laps
    def run_lap(self, ev: EvalNode, i: int) -> Lap:
        pr = self.p.protocol
        lap = Lap(index=i)
        self.laps.append(lap)
        log(f"lap {i}: waiting {pr['prestart_wait_s']} s before start")
        ev.sleep_sim(float(pr["prestart_wait_s"]))
        with ev.lock:
            hoc0, calls0 = ev.hoc_edges, len(ev.human_calls)
        ev.event("lap_start", lap=i, start=self.cell.start, goal=self.cell.goal)
        log(f"lap {i}: navigating {self.cell.start} -> {self.cell.goal}")
        handle, result = ev.send_goal(self.goal)
        t0, w0 = ev.now(), time.time()
        last = ev.pose()
        anchor, anchor_t, hoc_pause = (last[0], last[1]), t0, 0.0
        prev_t, retry_at = t0, None
        while True:
            time.sleep(0.2)
            now, pose = ev.now(), ev.pose()
            if pose is None:
                continue
            lap.path_length_m += math.hypot(pose[0] - last[0], pose[1] - last[1])
            last = pose
            dist = math.hypot(self.goal.x - pose[0], self.goal.y - pose[1])
            with ev.lock:
                waiting_for_human = ev.hoc_req
            if waiting_for_human:          # stopped by the HOC gate: not "stuck"
                hoc_pause += now - prev_t
            prev_t = now
            if dist <= float(pr["goal_tolerance_m"]):
                lap.result = "success"
            elif now - t0 > float(pr["lap_timeout_s"]):
                lap.result = "timeout"
            elif max(abs(pose[2]), abs(pose[3])) > math.radians(float(pr["flip_angle_deg"])):
                lap.result = "flipped"
            elif math.hypot(pose[0] - anchor[0], pose[1] - anchor[1]) > float(pr["stuck_radius_m"]):
                anchor, anchor_t, hoc_pause = (pose[0], pose[1]), now, 0.0
            elif now - anchor_t - hoc_pause > float(pr["stuck_timeout_s"]):
                lap.result = "stuck"
            if lap.result != "running":
                break
            if result.done() and result.result().status != GoalStatus.STATUS_SUCCEEDED:
                # Nav2 gave up (planner "start occupied", progress checker, ...): ask again after a short pause,
                # the semantic tiles around the robot may decay or the operator may change preferences meanwhile
                if retry_at is None:
                    retry_at = now + NAV2_RETRY_S
                elif now >= retry_at:
                    lap.nav2_goal_retries += 1
                    ev.event("nav2_retry", lap=i, status=int(result.result().status))
                    handle, result = ev.send_goal(self.goal)
                    retry_at = None
        lap.sim_time_s, lap.wall_time_s = round(ev.now() - t0, 2), round(time.time() - w0, 2)
        lap.final_goal_dist_m = round(dist, 2)
        lap.path_length_m = round(lap.path_length_m, 2)
        with ev.lock:
            lap.hoc_requests = ev.hoc_edges - hoc0
            lap.human_calls = ev.human_calls[calls0:]
        if not result.done():
            handle.cancel_goal_async()
        ev.stop_robot()
        ev.event("lap_end", **{k: v for k, v in vars(lap).items() if k != "human_calls"})
        log(f"lap {i}: {lap.result.upper()} in {lap.sim_time_s:.0f} s sim, {lap.path_length_m:.0f} m, "
            f"{lap.hoc_requests} HOC requests")
        return lap

    def reset(self, ev: EvalNode) -> None:
        """Teleport back to start and forget the costmaps; the simulation and the stack keep running."""
        self.sim.reset_robot(self.robot, self.world, self.start)
        ev.stop_robot(0.5)
        ev.clear_costmaps()
        ev.event("reset", to=self.cell.start)

    # -------------------------------------------------- metadata / main
    def metadata(self) -> dict:
        root = repo_root()
        bag_files = list(self.bag_dir.glob("*")) if self.bag_dir.exists() else []
        return {
            "run_id": self.run_id,
            "user": {"name": self.user, "slug": slug(self.user)},
            "robot": self.robot.name, "world": self.world.name,
            "start": {"name": self.cell.start, **vars(self.start)}, "goal": {"name": self.cell.goal, **vars(self.goal)},
            "init_prompt": self.cell.init_prompt,
            "status": self.status, "error": self.error,
            "started_at": self.started.isoformat(timespec="seconds"),
            "finished_at": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
            "protocol": self.p.protocol, "sim": self.p.sim,
            "laps": [vars(lap) for lap in self.laps],
            "bag": {"dir": f"data/bags/{self.run_id}", "profile": self.bag_profile, "size_mb": round(sum(f.stat().st_size for f in bag_files) / 1e6, 1)},
            "versions": {
                "isaaclab_experiments": git_sha(root),
                "anytraverse-ros-containerized": git_sha(root / "external" / "anytraverse-ros-containerized"),
                "anytraverse_ros": git_sha(root / "external" / "anytraverse-ros-containerized" / "src" / "perception" / "anytraverse_ros"),
                "semantic_segmentation_layer": git_sha(root / "external" / "anytraverse-ros-containerized" / "src" / "navigation" / "semantic_segmentation_layer"),
            },
        }

    def run(self) -> Path:
        """Run the experiment; always tears down and writes metadata. Returns the run's metadata file."""
        log(f"run {self.run_id}  (logs: {self.log_dir})")
        ev = None
        try:
            ev = self.bring_up()
            self.foxglove_prompt()
            self.start_bag()
            ev.clear_costmaps()
            n = int(self.p.protocol["laps"])
            for i in range(1, n + 1):
                self.run_lap(ev, i)
                self.reset(ev)
            self.status = records.COMPLETED
            ev.event("run_end", status=self.status)
            time.sleep(1.0)
        except KeyboardInterrupt:
            self.error = "interrupted by the evaluator (Ctrl+C)"
            log("interrupted: tearing down ...")
        except Exception as e:  # noqa: BLE001 - any failure must still tear down and be recorded
            self.error = f"{type(e).__name__}: {e}"
            log(f"\033[31mERROR\033[0m {self.error} (see {self.log_dir})")
        finally:
            for lap in self.laps:
                if lap.result == "running":
                    lap.result = "aborted"
            signal.signal(signal.SIGINT, signal.SIG_IGN)       # a second Ctrl+C must not skip the teardown
            if ev is not None:
                ev.destroy()
            if rclpy.ok():
                rclpy.shutdown()
            self.procs.stop()
            signal.signal(signal.SIGINT, signal.default_int_handler)
        path = records.write_run(self.metadata())
        log(f"metadata -> {path.relative_to(repo_root())}; bag -> data/bags/{self.run_id}")
        return path


def docker_images_missing() -> list[str]:
    """Compose services whose image is not built yet."""
    missing = []
    for svc, image in (("anytraverse", "anytraverse/perception:jazzy"), ("navigation", "anytraverse/navigation:jazzy"),
                       ("foxglove", "anytraverse/foxglove:jazzy")):
        if subprocess.run(["docker", "image", "inspect", image], capture_output=True).returncode != 0:
            missing.append(svc)
    return missing


def build_images(services: list[str]) -> None:
    log(f"first run: building docker images {services} (takes a while, only once)")
    env = dict(os.environ, CONFIG_DIR="/dev/null", INIT_PROMPT="-", ROBOTS_DIR="/dev/null")
    subprocess.run(COMPOSE + ["build", *services], cwd=repo_root(), env=env, check=True)


def check_ready(cell: Cell) -> list[str]:
    """Things that would make the run fail early, as human-readable problems."""
    problems = []
    w, r = World(cell.world), Robot(cell.robot)
    if not w.is_fetched():
        problems.append(f"world {w.name} not downloaded: run `git lfs pull --include 'assets/worlds/{w.name}/**'`")
    if not r.usd.exists():
        problems.append(f"robot {r.name} has no USD yet ({r.usd})")
    cfg = repo_root() / "external" / "anytraverse-ros-containerized" / "config" / "sim" / r.name
    if not (cfg / "nav2_params.yaml").exists():
        problems.append(f"no Nav2/AnyTraverse config for {r.name} ({cfg}); run `pixi run gen-configs`")
    if shutil.which("docker") is None:
        problems.append("docker is not installed")
    return problems


if __name__ == "__main__":
    sys.exit("use `pixi run eval`")
