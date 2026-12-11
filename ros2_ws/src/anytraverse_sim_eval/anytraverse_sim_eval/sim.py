"""ROS 2 client for the running Isaac Sim app (isaac/eval_app.py): load world, spawn, play, teleport.

Uses the standard `simulation_interfaces` services from isaacsim.ros2.sim_control, plus /eval/reset_robot from
eval_app.py for teleporting articulations (which /set_entity_state cannot do).

Smoke test (Isaac app must be running):
    pixi run ros2 run anytraverse_sim_eval sim_smoke --world w5_scrubland_windy --robot jackal [--start s1]
"""

from __future__ import annotations

import argparse
import time

import rclpy
from rclpy.node import Node
from simulation_interfaces.msg import Result, SimulationState
from simulation_interfaces.srv import (LoadWorld, SetEntityState, SetSimulationState, SpawnEntities)
from simulation_interfaces.msg import SpawnEntity as SpawnEntityMsg

from .world import Pose2D, Robot, World, yaw_to_quat

ROBOT_PRIM = "/World/{name}"


class SimError(RuntimeError):
    """A simulation_interfaces call returned a non-OK result."""


class SimClient:
    """Thin synchronous wrapper over the simulator services."""

    def __init__(self, node: Node) -> None:
        self.node = node
        self._clients: dict = {}

    def _call(self, srv_type: type, name: str, request: object, timeout: float = 120.0) -> object:
        cli = self._clients.get(name) or self.node.create_client(srv_type, name)
        self._clients[name] = cli
        if not cli.wait_for_service(timeout_sec=timeout):
            raise SimError(f"{name}: service not available after {timeout:.0f} s")
        fut = cli.call_async(request)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        if not fut.done():
            raise SimError(f"{name}: no response after {timeout:.0f} s")
        res = fut.result()
        if res.result.result != Result.RESULT_OK:
            raise SimError(f"{name}: {res.result.error_message or res.result.result}")
        return res

    def wait_ready(self, timeout: float = 600.0) -> None:
        """Block until the Isaac app's services are up (first start compiles shaders: minutes)."""
        for name, t in (("/load_world", LoadWorld), ("/eval/reset_robot", SetEntityState)):
            cli = self.node.create_client(t, name)
            if not cli.wait_for_service(timeout_sec=timeout):
                raise SimError(f"Isaac Sim did not come up: {name} missing after {timeout:.0f} s")

    def set_state(self, state: int) -> None:
        req = SetSimulationState.Request()
        req.state = SimulationState(state=state)
        self._call(SetSimulationState, "/set_simulation_state", req)

    def load_world(self, world: World) -> None:
        self.set_state(SimulationState.STATE_STOPPED)
        req = LoadWorld.Request()
        req.uri = str(world.usdz)
        self._call(LoadWorld, "/load_world", req, timeout=900.0)

    def spawn_robot(self, robot: Robot, world: World, start: Pose2D) -> str:
        """Reference the robot USD at /World/<robot> on the terrain at `start`. Returns the prim path."""
        ent = SpawnEntityMsg()
        ent.name = ROBOT_PRIM.format(name=robot.name)
        ent.allow_renaming = False
        ent.entity_resource.uri = str(robot.usd)
        self._fill_pose(ent.initial_pose.pose, start, world.spawn_height(start, robot))
        ent.initial_pose.header.frame_id = "world"
        req = SpawnEntities.Request()
        req.spawn_requests = [ent]
        self._call(SpawnEntities, "/spawn_entities", req)
        return ent.name

    def play(self) -> None:
        self.set_state(SimulationState.STATE_PLAYING)

    def reset_robot(self, robot: Robot, world: World, start: Pose2D) -> None:
        """Teleport the robot back to `start` (zero velocity) without stopping the simulation."""
        req = SetEntityState.Request()
        req.entity = ROBOT_PRIM.format(name=robot.name)
        req.state.header.frame_id = "world"
        self._fill_pose(req.state.pose, start, world.spawn_height(start, robot))
        self._call(SetEntityState, "/eval/reset_robot", req, timeout=60.0)

    @staticmethod
    def _fill_pose(pose: object, p: Pose2D, z: float) -> None:
        pose.position.x, pose.position.y, pose.position.z = p.x, p.y, z
        qx, qy, qz, qw = yaw_to_quat(p.yaw)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qx, qy, qz, qw


def smoke_main() -> None:
    """Load a world, spawn a robot, play; optionally teleport it back after --teleport-after seconds."""
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--world", required=True)
    ap.add_argument("--robot", required=True)
    ap.add_argument("--start", default="s1")
    ap.add_argument("--teleport-after", type=float, default=0.0)
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("sim_smoke")
    sim, world, robot = SimClient(node), World(a.world), Robot(a.robot)
    start = world.point(a.start)
    t = time.time()
    sim.wait_ready()
    sim.load_world(world)
    print(f"[smoke] world loaded in {time.time() - t:.1f} s")
    sim.spawn_robot(robot, world, start)
    sim.play()
    print(f"[smoke] {robot.name} spawned at {a.start} and playing")
    if a.teleport_after > 0:
        time.sleep(a.teleport_after)
        sim.reset_robot(robot, world, start)
        print("[smoke] teleported back to start")
    node.destroy_node()
    rclpy.shutdown()
