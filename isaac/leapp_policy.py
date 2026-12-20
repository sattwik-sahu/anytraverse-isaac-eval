"""Run a LEAPP-exported locomotion policy (ONNX + yaml) on one simulated robot. Used for the Unitree Go1 and Go2.

The bundle describes itself: the yaml names every input, output and state tensor, and the network carries its own
observation scaling, history and PD gains. Inference is one small MLP on one CPU thread (~0.1 ms), no torch, no GPU.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml


class LeappPolicy:
    """The network and its recurrent state (observation history, last action)."""

    def __init__(self, folder: Path) -> None:
        import onnxruntime as ort

        cfg_path = next(folder.glob("*.yaml"))
        cfg = yaml.safe_load(cfg_path.read_text())
        (name, model), = cfg["models"].items()
        onnx = folder / model["parameters"]["model_path"]
        if onnx.stat().st_size < 1024:
            raise FileNotFoundError(f"{onnx} is an LFS pointer: run `git lfs pull --include 'assets/policies/**'`")
        opt = ort.SessionOptions()
        opt.intra_op_num_threads = opt.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(onnx), opt, providers=["CPUExecutionProvider"])
        self.period = 1.0 / float(cfg["pipeline"]["configs"]["frequency"])
        self.shapes = {t["name"]: t["shape"] for t in model["inputs"]}
        self.feedback = {src.split("/", 1)[1]: [d.split("/", 1)[1] for d in dst]
                         for src, dst in cfg["pipeline"]["feedback_flow"].items()}
        self.outputs = [t["name"] for t in model["outputs"]]
        named = {t["name"]: t["element_names"][-1] for t in model["inputs"] + model["outputs"] if "element_names" in t}
        self.in_joints, self.out_joints = named["robot_joint_pos"], named["joint_pos"]
        self.reset()

    def reset(self) -> None:
        self.state = {n: np.zeros(s, np.float32) for n, s in self.shapes.items()}

    def step(self, ang_vel_b, quat_xyzw, command, joint_pos, joint_vel) -> dict[str, np.ndarray]:
        """One control step. Joint arrays are in `in_joints` order, the result in `out_joints` order."""
        for n, v in (("robot_root_ang_vel_b", ang_vel_b), ("robot_root_quat_w", quat_xyzw), ("base_velocity", command),
                     ("robot_joint_pos", joint_pos), ("robot_joint_vel", joint_vel)):
            self.state[n] = np.asarray(v, np.float32).reshape(self.shapes[n])
        out = dict(zip(self.outputs, self.session.run(self.outputs, self.state)))
        for src, targets in self.feedback.items():
            for t in targets:
                self.state[t] = out[src]
        return {n: out[n][0] for n in ("joint_pos", "joint_pos_kp_gains", "joint_pos_kd_gains")}


DEFAULT_POSE = {"L_hip": 0.1, "R_hip": -0.1, "FL_thigh": 0.8, "FR_thigh": 0.8, "RL_thigh": 1.0, "RR_thigh": 1.0,
                "calf": -1.5}
ARMATURE = 0.01
# hip and thigh motors are the same; the knee's gearing differs: (torque in Nm, speed in rad/s)
MOTOR_LIMIT = {"hip": (23.7, 30.1), "thigh": (23.7, 30.1)}
KNEE_LIMIT = {"go1": (35.55, 20.06), "go2": (45.43, 15.70)}


class LeappRunner:
    """Same interface as Isaac's RobotPolicyRunner, as far as isaac/quadruped_controller.py uses it."""

    def __init__(self, folder: Path, prim_path: str, physics_hz: float, position, orientation) -> None:
        self.policy = LeappPolicy(folder)
        self.limits = MOTOR_LIMIT | {"calf": KNEE_LIMIT[folder.name.split("_")[0]]}
        self.prim_path, self.physics_dt = prim_path, 1.0 / physics_hz
        self.position, self.orientation = list(position), list(orientation)
        self.articulation = None
        self._time = 0.0

    def spawn(self) -> None:
        """Author the motor model the policy was trained with. The timeline must be stopped."""
        import omni.usd
        from pxr import PhysxSchema, Usd, UsdPhysics

        zero = np.zeros(12)
        gains = self.policy.step(np.zeros(3), [0, 0, 0, 1], np.zeros(3), zero, zero)
        kp = dict(zip(self.policy.out_joints, gains["joint_pos_kp_gains"]))
        kd = dict(zip(self.policy.out_joints, gains["joint_pos_kd_gains"]))
        self.policy.reset()
        stage = omni.usd.get_context().get_stage()
        for p in Usd.PrimRange(stage.GetPrimAtPath(self.prim_path)):
            if p.HasAPI(UsdPhysics.ArticulationRootAPI):
                PhysxSchema.PhysxArticulationAPI.Apply(p).CreateEnabledSelfCollisionsAttr(False)
            if p.GetName() not in kp:
                continue
            drive = UsdPhysics.DriveAPI.Apply(p, "angular")         # USD angles are degrees
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(float(kp[p.GetName()]) * math.pi / 180)
            drive.CreateDampingAttr(float(kd[p.GetName()]) * math.pi / 180)
            torque, speed = self.limits[p.GetName().split("_")[1]]
            drive.CreateMaxForceAttr(torque)
            joint = PhysxSchema.PhysxJointAPI.Apply(p)
            joint.CreateArmatureAttr(ARMATURE)
            joint.CreateMaxJointVelocityAttr(math.degrees(speed))

    def connect(self) -> None:
        """Bind to the running simulation (timeline playing)."""
        from isaacsim.core.experimental.prims import Articulation

        art = Articulation(_articulation_path(self.prim_path))
        names = list(art.dof_names)
        self._in = [names.index(j) for j in self.policy.in_joints]
        self._out = [names.index(j) for j in self.policy.out_joints]
        self._default = np.array([[next(v for k, v in DEFAULT_POSE.items() if k in n) for n in names]], np.float32)
        self.articulation = art

    def restart_from_default_state(self, _command=None) -> None:
        """Stand at the spawn pose with bent legs and an empty history."""
        a = self.articulation
        a.set_world_poses(positions=[self.position], orientations=[self.orientation])
        a.set_velocities(linear_velocities=[[0.0] * 3], angular_velocities=[[0.0] * 3])
        a.set_dof_positions(self._default)
        a.set_dof_velocities(np.zeros_like(self._default))
        a.set_dof_position_targets(self._default)
        self.policy.reset()
        self._time = 0.0

    def step(self, dt: float, command) -> None:
        """Call every physics step; the network runs at its own rate (50 Hz)."""
        self._time -= dt
        if self._time > 1e-6:
            return
        self._time += self.policy.period
        a = self.articulation
        _, quat = a.get_world_poses()
        w, x, y, z = quat.numpy()[0]
        _, ang = a.get_velocities()
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        out = self.policy.step(rot.T @ ang.numpy()[0], [x, y, z, w], command,
                               a.get_dof_positions().numpy()[0, self._in], a.get_dof_velocities().numpy()[0, self._in])
        a.set_dof_position_targets(out["joint_pos"][None], dof_indices=self._out)

    def close(self) -> None:
        self.articulation = None


def _articulation_path(prim_path: str) -> str:
    import omni.usd
    from pxr import Usd, UsdPhysics

    root = omni.usd.get_context().get_stage().GetPrimAtPath(prim_path)
    return next(str(p.GetPath()) for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
