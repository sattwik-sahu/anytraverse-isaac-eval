"""cmd_vel -> locomotion policy for the legged robots (runs inside isaac/eval_app.py).

No training: uses the flat-terrain policies bundled with Isaac Sim 6.2 (isaacsim.robot.policy.examples, Spot and
Go2 specs; weights are downloaded from NVIDIA's asset server and cached). The generic RobotPolicyRunner owns the
policy; this class feeds it /<robot>/cmd_vel on every physics step and restarts it after a teleport.
"""

from __future__ import annotations

import threading
import time

import carb
import numpy as np
from geometry_msgs.msg import Twist
from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
from isaacsim.robot.policy.examples import RobotPolicyRunner, get_go2_spec, get_spot_spec

SPECS = {"spot": get_spot_spec, "go2": get_go2_spec}
CMD_TIMEOUT_S = 0.5   # no cmd_vel for this long (wall time) -> stand still


class QuadrupedController:
    """Drive one legged robot with its bundled locomotion policy.

    Args:
        prim_path: The robot's root prim (as spawned by /spawn_entities). Must be authored and the timeline stopped.
        info: The robot's `anytraverse:robot` customData (name, policy, max_speed).
        node: rclpy node used for the cmd_vel subscription.
        position: Spawn position (world), used as the policy's default (reset) root state.
        orientation: Spawn orientation (w, x, y, z).
    """

    def __init__(self, prim_path: str, info: dict, node, position, orientation) -> None:
        self.name = info["name"]
        self.max_speed = float(info.get("max_speed", 1.0))
        self.runner = RobotPolicyRunner(SPECS[info["policy"]](), prim_path=prim_path,
                                        position=list(position), orientation=list(orientation))
        self.runner.spawn()                      # reuses the existing prim; authors the policy's drive/body props
        self._cmd = np.zeros(3)
        self._cmd_t = 0.0
        self._lock = threading.Lock()
        self._ready = False
        self._failed = False
        node.create_subscription(Twist, f"/{self.name}/cmd_vel", self._on_cmd, 10)
        self._cb = SimulationManager.register_callback(self._on_physics_step, IsaacEvents.POST_PHYSICS_STEP)

    @property
    def physics_hz(self) -> float:
        """Physics rate the policy was trained at (the app switches the scene to it)."""
        return 1.0 / self.runner.physics_dt

    def _on_cmd(self, msg: Twist) -> None:
        v = np.array([msg.linear.x, msg.linear.y, msg.angular.z])
        v[:2] = np.clip(v[:2], -self.max_speed, self.max_speed)
        v[2] = np.clip(v[2], -2.0, 2.0)
        with self._lock:
            self._cmd, self._cmd_t = v, time.time()

    def _command(self) -> list[float]:
        with self._lock:
            return (self._cmd if time.time() - self._cmd_t < CMD_TIMEOUT_S else np.zeros(3)).tolist()

    def _on_physics_step(self, dt: float, _context: object) -> None:
        if self._failed or self.runner.articulation is None:
            return
        try:
            if not self.runner.articulation.is_physics_tensor_entity_valid():
                self._ready = False
                return
            if self._ready:
                self.runner.step(dt, self._command())
            else:                                 # first step, or after a teleport: stand up at the spawn pose
                self.runner.restart_from_default_state([0.0, 0.0, 0.0])
                self._ready = True
        except Exception as e:  # noqa: BLE001 - a physics callback must not raise
            self._failed = True
            carb.log_error(f"quadruped controller {self.name} stopped: {e}")

    def reset(self) -> None:
        """Back to the spawn pose (= lap start) in the default stance, on the next physics step."""
        self._ready = False
        with self._lock:
            self._cmd = np.zeros(3)

    def close(self) -> None:
        SimulationManager.deregister_callback(self._cb)
        self.runner.close()
