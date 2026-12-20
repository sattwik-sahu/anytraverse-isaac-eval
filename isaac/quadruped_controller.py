"""cmd_vel -> locomotion policy for the legged robots (runs inside isaac/eval_app.py).

Policies (`policy:` in tools/robots/specs.yaml), both in assets/policies/ (Git LFS):
  go1_fast     blind offroad Go1 policy, commands up to 2 m/s (LEAPP export, ONNX, isaac/leapp_policy.py)
  go2_fast     the same for the Go2's body
This class feeds the policy /<robot>/cmd_vel on every physics step and restarts it after a teleport.
"""

from __future__ import annotations

import threading
import time
from pathlib import Path

import carb
import numpy as np
from geometry_msgs.msg import Twist
from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
from leapp_policy import LeappRunner

POLICIES = Path(__file__).resolve().parents[1] / "assets" / "policies"
LEAPP_PHYSICS_HZ = 200.0
# These policies stand still for commands smaller than ~0.33 (norm of m/s, m/s, rad/s): in training, standing cost
# almost no reward there. Smaller commands are scaled up to this size, keeping their direction (= the same curve).
MIN_COMMAND = 0.36
CMD_TIMEOUT_S = 0.5   # no cmd_vel for this long (wall time) -> stand still


class QuadrupedController:
    """Drive one legged robot with its locomotion policy.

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
        self.runner = LeappRunner(POLICIES / info["policy"], prim_path, LEAPP_PHYSICS_HZ, position, orientation)
        self.runner.spawn()                      # reuses the existing prim; authors the policy's drive/body props
        self.min_command = MIN_COMMAND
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
        size = float(np.linalg.norm(v))
        if 0.02 < size < self.min_command:
            v *= self.min_command / size
        with self._lock:
            self._cmd, self._cmd_t = v, time.time()

    def _command(self) -> list[float]:
        with self._lock:
            return (self._cmd if time.time() - self._cmd_t < CMD_TIMEOUT_S else np.zeros(3)).tolist()

    def _on_physics_step(self, dt: float, _context: object) -> None:
        if self._failed:
            return
        try:
            if self.runner.articulation is None:
                self.runner.connect()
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
