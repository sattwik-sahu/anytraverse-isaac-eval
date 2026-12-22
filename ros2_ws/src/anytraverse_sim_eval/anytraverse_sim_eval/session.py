"""A session: a robot in a world, simulated, with its ROS 2 topics and Isaac Sim's ROS 2 services. Extensions (the
AnyTraverse stack, stack.py) and experiments run on top of one.

Start order: zenohd (host) -> Isaac Sim app (host) [-> stack containers, in parallel] -> load world, spawn robot,
play -> robot helpers (robot_io.launch.py) -> wait for the robot's pose [-> wait for the stack].

`pixi run spawn` keeps a bare session open, `pixi run sim` one with the stack. `pixi run eval` joins either (adding the
stack to a bare one for the experiment), or opens its own for one experiment. Only one session can be open: its owner
holds a lock on data/logs/session.json, which the kernel releases even if the owner crashes.
"""

from __future__ import annotations

import fcntl
import json
import os
import shutil
import signal
import socket
import subprocess
import time
from pathlib import Path
from typing import IO

import rclpy
import rclpy.signals

from .config import Cell, Params
from .processes import Processes, log
from .ros_node import RosNode
from .sim import SimClient
from .stack import AnyTraverseStack, check_stack_ready, config_dir
from .world import Robot, World, repo_root

__all__ = ["Processes", "Session", "log"]


def port_open(port: int) -> bool:
    with socket.socket() as s:
        s.settimeout(0.5)
        return s.connect_ex(("127.0.0.1", port)) == 0


def logs_dir() -> Path:
    return repo_root() / "data" / "logs"


def lock_file(name: str) -> IO[str] | None:
    """Open and lock data/logs/<name>; None if another process holds it. Closing the file releases the lock."""
    logs_dir().mkdir(parents=True, exist_ok=True)
    f = open(logs_dir() / name, "a+")
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        f.close()
        return None
    return f


def is_locked(name: str) -> bool:
    f = lock_file(name)
    if f is not None:
        f.close()
    return f is None


class Session:
    """Robot + world, optionally with the AnyTraverse stack. `open()` one, or `join()` the one kept open.

    Attributes:
        cell: Robot, world, start, goal and prompt of this session.
        owned: True if this process started it, so `close()` shuts it down. A joined session stays open.
        stack: The AnyTraverse stack, None in a bare session. A stack this process added is taken down by `close()`.
        ros, sim: ROS helper node and simulator client, set by `open()` / `join()`.
    """

    def __init__(self, cell: Cell, owned: bool) -> None:
        self.cell, self.owned = cell, owned
        self.world, self.robot = World(cell.world), Robot(cell.robot)
        self.start = self.world.point(cell.start)
        self.procs: Processes | None = None
        self.stack: AnyTraverseStack | None = None
        self.lock: IO[str] | None = None
        self.ros: RosNode | None = None

    # -------------------------------------------------- open / join / close
    @staticmethod
    def running() -> dict | None:
        """{"owner": "spawn" | "sim" | "eval", "ready": bool, "stack": bool, "cell": {...}} of the open session, None if
        there is none."""
        if not is_locked("session.json"):
            return None
        try:
            return json.loads((logs_dir() / "session.json").read_text())
        except json.JSONDecodeError:            # its owner is writing it right now
            time.sleep(0.2)
            return json.loads((logs_dir() / "session.json").read_text())

    @classmethod
    def open(cls, params: Params, cell: Cell, isaac_path: str, log_dir: Path, owner: str,
             stack: bool = True) -> "Session":
        """Start everything and wait until it is ready. Cleans up after itself on failure.

        Args:
            stack: Also start the AnyTraverse stack (False: a bare robot in a world).
        """
        self = cls(cell, owned=True)
        self.lock = lock_file("session.json")
        if self.lock is None:
            raise RuntimeError("another simulation is already running")
        try:
            log_dir.mkdir(parents=True, exist_ok=True)
            if stack:
                self.stack = AnyTraverseStack(cell, params, log_dir)
            self._write_state(owner, ready=False)
            self.procs = Processes(log_dir)
            self._bring_up(params, isaac_path)
            self._write_state(owner, ready=True)
        except BaseException:                   # also Ctrl+C while loading
            self.close()
            raise
        return self

    @classmethod
    def join(cls, params: Params, log_dir: Path) -> "Session":
        """Use the session kept open by `pixi run sim` or `pixi run spawn`, with the robot back at the start.

        With the stack running, AnyTraverse is restarted, so that it starts without memory of earlier runs (its history
        would hide operator calls). A bare session gets the stack for as long as this session object is open.
        """
        state = cls.running()
        if state is None:
            raise RuntimeError("no simulation is running")
        if not state["ready"]:
            log("waiting for the running simulation to finish loading ...")
        while state is not None and not state["ready"]:
            time.sleep(1.0)
            state = cls.running()
        if state is None:
            raise RuntimeError("the simulation stopped while loading")
        self = cls(Cell(**state["cell"]), owned=False)
        try:
            self._connect("eval_orchestrator")
            self.sim.reset_robot(self.robot, self.world, self.start)
            if state.get("stack", True):
                AnyTraverseStack.restart_anytraverse(self.ros)
            else:
                log("adding AnyTraverse and Nav2 to the running simulation (taken down again at the end) ...")
                self.stack = AnyTraverseStack(self.cell, params, log_dir)
                self.stack.start()
            AnyTraverseStack.wait_ready(self.ros)
        except BaseException:
            self.close()
            raise
        return self

    def close(self) -> None:
        """Shut down what this process started. Safe to call twice; a second Ctrl+C doesn't interrupt it."""
        old = signal.signal(signal.SIGINT, signal.SIG_IGN)
        for step in (self.disconnect, self.stack.stop if self.stack else None, self.procs.stop if self.procs else None):
            if step is None:
                continue
            try:                                # each step runs even if an earlier one fails
                step()
            except Exception as e:  # noqa: BLE001
                log(f"teardown: {type(e).__name__}: {e}")
        if self.lock is not None:
            self.lock.close()
        signal.signal(signal.SIGINT, old)

    def disconnect(self) -> None:
        """Leave ROS; the simulation keeps running."""
        if self.ros is not None:
            self.ros.destroy()
            self.ros = None
        rclpy.try_shutdown()

    def alive(self) -> bool:
        """False once Isaac Sim or (joined session) the process keeping it open is gone."""
        if not self.owned:
            return is_locked("session.json")
        return all(p.poll() is None for name, p in self.procs.procs if name == "isaac")

    # -------------------------------------------------- parts
    def _write_state(self, owner: str, ready: bool) -> None:
        self.lock.seek(0)
        self.lock.truncate()
        self.lock.write(json.dumps({"owner": owner, "ready": ready, "stack": self.stack is not None,
                                    "cell": vars(self.cell)}))
        self.lock.flush()

    def _connect(self, node_name: str) -> None:
        # Ctrl+C is ours (KeyboardInterrupt -> teardown); rclpy's own handler would shut ROS down underneath us
        rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        self.sim = SimClient(rclpy.create_node(f"{node_name}_client"))
        self.ros = RosNode(node_name, self.robot.name, self.alive)

    def _bring_up(self, params: Params, isaac_path: str) -> None:
        r, w, p = self.robot, self.world, params
        if not port_open(7447):
            log("starting Zenoh router")
            self.procs.start("zenohd", ["ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"])
            time.sleep(2.0)
        log("starting Isaac Sim (headless) ...")
        self.procs.start("isaac", ["tools/run_isaac.sh", "isaac/eval_app.py",
                                   "--physics-hz", str(p.sim["physics_hz"]), "--render-hz", str(p.sim["render_hz"]),
                                   "--follow-res", str(p.sim["follow_cam_res"])],
                         env=dict(os.environ, isaac_sim_package_path=isaac_path))
        if self.stack is not None:              # the containers load while Isaac starts
            self.stack.start()
        self._connect("sim_session")
        self.sim.wait_ready()
        log(f"loading world {w.name} ...")
        self.sim.load_world(w)
        self.sim.spawn_robot(r, w, self.start)
        self.sim.play()
        s, z = self.start, w.spawn_height(self.start, r)
        self.procs.start("robot_io", [
            "ros2", "launch", "anytraverse_sim_eval", "robot_io.launch.py", f"robot:={r.name}", f"urdf:={r.urdf}",
            f"x:={s.x}", f"y:={s.y}", f"z:={z}", f"yaw:={s.yaw}"])
        log("waiting for the robot (TF map -> base_link) ...")
        self.ros.wait("TF map -> base_link", lambda: self.ros.pose() is not None, 300)
        if self.stack is not None:
            AnyTraverseStack.wait_ready(self.ros)


def foxglove_help(robot: str) -> str:
    layout, panel = config_dir(robot) / f"anytraverse_{robot}.json", repo_root() / "foxglove" / "anytraverse-hoc-panel.foxe"
    return f"""
\033[1m Open Foxglove\033[0m  (https://app.foxglove.dev or the desktop app)
   1. Open connection -> Foxglove WebSocket -> ws://localhost:8765
   2. Layout -> Import from file:  {layout}
   3. Once only: install the HOC panel extension (drag & drop / double-click):  {panel}
 Use the HOC panel to answer AnyTraverse's operator calls: "Send HOC" sends your prompt, "OK" sends "ok".
 Robot heading for danger? Hold the Teleop buttons: they overrule AnyTraverse and Nav2. 1 s after you let go,
 the robot drives on by itself. Every takeover is counted in the run record.
"""


def docker_images_missing() -> list[str]:
    """Compose services whose image is not built yet."""
    missing = []
    for svc, image in (("anytraverse", "anytraverse/perception:jazzy"), ("navigation", "anytraverse/navigation:jazzy"),
                       ("foxglove", "anytraverse/foxglove:jazzy")):
        if subprocess.run(["docker", "image", "inspect", image], capture_output=True).returncode != 0:
            missing.append(svc)
    return missing


def check_ready(cell: Cell, stack: bool = True) -> list[str]:
    """Things that would make the run fail early, as human-readable problems.

    Args:
        stack: Also check what the AnyTraverse stack needs.
    """
    problems = []
    w, r = World(cell.world), Robot(cell.robot)
    if not w.is_fetched():
        problems.append(f"world {w.name} not downloaded: run `git lfs pull --include 'assets/worlds/{w.name}/**'`")
    if not r.usd.exists():
        problems.append(f"robot {r.name} has no USD yet ({r.usd})")
    if stack:
        problems += check_stack_ready(r)
        if shutil.which("docker") is None:
            problems.append("docker is not installed")
    return problems
