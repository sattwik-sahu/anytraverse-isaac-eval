"""cmd_vel -> locomotion policy for the legged robots (runs inside isaac/eval_app.py).

Policies (`policy:` in tools/robots/specs.yaml):
  go2          Isaac Sim 6.2's bundled flat-terrain Go2 policy (downloaded from NVIDIA's asset server, cached)
  go1_fast     go1_bare trained on for commands up to 2 m/s (LEAPP export, ONNX, isaac/leapp_policy.py)
  go2_fast     the same for the Go2's body
  go1_bare     blind offroad Go1 policy (LEAPP export, ONNX, isaac/leapp_policy.py), trained without a payload
  go1_payload  same, trained with 0-4 kg on the back and 0-20 ms motor delay
  go2_offroad  blind Go2 policy trained for the eval worlds' rolling terrain (training/go2_rough/), stored in
               assets/policies/go2_offroad/ (LFS); same 48-dim observations / 12 joint actions as the bundled one
The generic RobotPolicyRunner owns the policy; this class feeds it /<robot>/cmd_vel on every physics step and
restarts it after a teleport.
"""

from __future__ import annotations

import threading
import time
from pathlib import Path

import carb
import numpy as np
from geometry_msgs.msg import Twist
from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
from isaacsim.robot.policy.examples import PolicyArtifact, RobotPolicyRunner, get_go2_spec
from leapp_policy import LeappRunner

POLICIES = Path(__file__).resolve().parents[1] / "assets" / "policies"
GO2_OFFROAD_DIR = POLICIES / "go2_offroad"
GO2_OFFROAD_SHA256 = "554650e50011b17e2df4801605ade2201ae1a7120a8ccd519ba9583c9149d9ea"  # sha256 of policy.pt, pinned here (TorchScript needs a trusted digest)


def get_go2_offroad_spec():
    """The bundled Go2 spec with our offroad policy files instead of NVIDIA's flat-terrain ones."""
    d = GO2_OFFROAD_DIR
    if not (d / "policy.pt").is_file() or (d / "policy.pt").stat().st_size < 1024:
        raise FileNotFoundError(f"{d / 'policy.pt'} missing or an LFS pointer: run `git lfs pull --include 'assets/policies/**'`")
    artifact = PolicyArtifact.from_files(str(d / "policy.pt"), str(d / "env.yaml"), str(d / "IO_descriptors.yaml"),
                                         model_sha256=GO2_OFFROAD_SHA256)
    return get_go2_spec(name="go2_offroad_blind", engines={"physx": artifact})


SPECS = {"go2": get_go2_spec, "go2_offroad": get_go2_offroad_spec}
LEAPP_PHYSICS_HZ = 200.0
# These policies stand still for commands smaller than ~0.33 (norm of m/s, m/s, rad/s): in training, standing cost
# almost no reward there. Smaller commands are scaled up to this size, keeping their direction (= the same curve).
MIN_COMMAND = {"go1_bare": 0.36, "go1_payload": 0.36, "go1_fast": 0.36, "go2_fast": 0.36}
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
        if info["policy"] not in SPECS:
            self.runner = LeappRunner(POLICIES / info["policy"], prim_path, LEAPP_PHYSICS_HZ, position, orientation)
        else:
            self.runner = RobotPolicyRunner(SPECS[info["policy"]](), prim_path=prim_path,
                                            position=list(position), orientation=list(orientation))
        self.runner.spawn()                      # reuses the existing prim; authors the policy's drive/body props
        self.min_command = MIN_COMMAND.get(info["policy"], 0.0)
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
                if not isinstance(self.runner, LeappRunner):
                    return                        # Isaac's runner connects by itself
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
