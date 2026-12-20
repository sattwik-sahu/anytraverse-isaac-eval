"""What experiments need from ROS: drive to a goal, know where the robot is, count operator calls and teleop."""

from __future__ import annotations

import json
import math
import threading
import time
from collections.abc import Callable

import rclpy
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

from .world import Pose2D, yaw_to_quat

TELEOP_GAP_S = 1.0  # sim seconds without teleop commands that end a takeover (= twist_mux timeout)


class RosNode:
    """ROS side of an experiment: Nav2 goal, costmap clearing, TF pose, HOC counting, /eval/events.

    Args:
        name: ROS node name.
        robot: Robot name (topic prefix).
        alive: Says whether the simulation is still up; every wait stops with an error when it isn't.
    """

    def __init__(self, name: str, robot: str, alive: Callable[[], bool]) -> None:
        self.node = rclpy.create_node(name, parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.robot, self.alive = robot, alive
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
        self.teleop_last = -math.inf
        self.teleop_takeovers = 0
        self.teleop_time = 0.0
        self.node.create_subscription(Twist, f"/{robot}/cmd_vel_teleop", self._on_teleop, 10)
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

    def _on_teleop(self, _: Twist) -> None:
        now = self.now()
        with self.lock:
            if now - self.teleop_last > TELEOP_GAP_S:
                self.teleop_takeovers += 1
            else:
                self.teleop_time += now - self.teleop_last
            self.teleop_last = now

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

    def check_alive(self) -> None:
        if not self.alive():
            raise RuntimeError("the simulation stopped")

    def wait(self, what: str, cond: Callable[[], bool], timeout: float, poll: float = 0.5) -> None:
        t0 = time.time()
        while not cond():
            self.check_alive()
            if time.time() - t0 > timeout:
                raise TimeoutError(f"timed out after {timeout:.0f} s waiting for {what}")
            time.sleep(poll)

    def sleep_sim(self, seconds: float) -> None:
        t0 = self.now()
        while self.now() - t0 < seconds:
            self.check_alive()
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
