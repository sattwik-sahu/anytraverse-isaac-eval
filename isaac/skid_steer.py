"""Yaw-rate loop for the simulated skid-steer robots (Husky, Warthog, Scout 2.0).

A skid-steer robot turns by dragging its tyres sideways. On a real tyre forward and sideways grip share one friction
limit: a tyre that already slips sideways resists turning much less. PhysX limits the two directions separately, so on a
robot about as long as it is wide the sideways drag cancels the wheels' turning moment: the wheels spin at the right
speed but the body turns at 0-20 % of the commanded rate (tools/drive_test.py shows it).

Real bases also close this loop, with a gyro in the motor controller. This class does the same with a moment about the
body's z axis: PI control on the yaw rate, never more than the tyres' sideways drag moment. Wheels, traction on slopes
and tipping stay plain PhysX.
"""

from __future__ import annotations

import numpy as np

KP, KI = 30.0, 200.0        # 1/s, 1/s^2, times the robot's yaw inertia
MU = 0.8                    # upper bound of tyre friction, sets the largest moment
AZ_MAX = 3.0                # rad/s^2, how fast the commanded yaw rate may change


class YawRateLoop:
    """PI yaw-rate controller for one robot.

    Args:
        mass: Total robot mass [kg].
        wheelbase: Distance between the first and last axle [m].
        track: Distance between left and right wheels [m].
    """

    def __init__(self, mass: float, wheelbase: float, track: float, kp: float = KP, ki: float = KI) -> None:
        self.inertia = mass * (wheelbase**2 + track**2) / 6.0
        self.limit = MU * mass * 9.81 * wheelbase / 2.0
        self.kp, self.ki = kp, ki
        self.reset()

    def reset(self) -> None:
        self.target = self.integral = 0.0

    def moment(self, wz_cmd: float, wz: float, moving: bool, dt: float) -> float:
        """Moment about body z [Nm] for this physics step. A robot told to stand still gets none."""
        if not moving:
            self.reset()
            return 0.0
        self.target += float(np.clip(wz_cmd - self.target, -AZ_MAX * dt, AZ_MAX * dt))
        e = self.target - wz
        self.integral = float(np.clip(self.integral + self.inertia * self.ki * e * dt, -self.limit, self.limit))
        return float(np.clip(self.inertia * self.kp * e + self.integral, -self.limit, self.limit))


class SkidSteerController:
    """Runs a YawRateLoop on a spawned wheeled robot, fed by /<robot>/cmd_vel (the wheels have their own ROS graph).

    Args:
        articulation: The robot's Articulation (physics running).
        prim: The robot's root prim.
        info: The robot's `anytraverse:robot` customData.
        node: rclpy node for the cmd_vel subscription.
    """

    def __init__(self, articulation, prim, info: dict, node) -> None:
        import omni.physx
        from geometry_msgs.msg import Twist
        from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
        from pxr import PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics, UsdUtils

        bodies = [p for p in Usd.PrimRange(prim) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        base = next(p for p in bodies if p.GetName() == info["base_frame"])
        cache = UsdGeom.XformCache()
        axles = [cache.ComputeRelativeTransform(p, base)[0].ExtractTranslation()[0] for p in bodies
                 if "wheel" in p.GetName().lower()]
        mass = sum(UsdPhysics.MassAPI(p).GetMassAttr().Get() or 0.0 for p in bodies)
        self.loop = YawRateLoop(mass, max(axles) - min(axles), float(info["track"]))
        self.art = articulation
        self._cmd = (0.0, 0.0)
        self._physx = omni.physx.get_physx_simulation_interface()
        self._stage = UsdUtils.StageCache.Get().GetId(prim.GetStage()).ToLongInt()
        self._body = PhysicsSchemaTools.sdfPathToInt(str(base.GetPath()))
        self._manager = SimulationManager
        self._sub = node.create_subscription(Twist, f"/{info['name']}/cmd_vel", self._on_cmd, 10)
        self._cb = SimulationManager.register_callback(self._on_physics_step, IsaacEvents.POST_PHYSICS_STEP)

    def _on_cmd(self, msg) -> None:
        self._cmd = (msg.linear.x, msg.angular.z)

    def _on_physics_step(self, dt: float, _context: object) -> None:
        if not self.art.is_physics_tensor_entity_valid():
            return
        vx, wz = self._cmd
        w, x, y, z = self.art.get_world_poses()[1].numpy()[0]
        up = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])   # body z in the world
        rate = float(self.art.get_velocities()[1].numpy()[0] @ up)
        m = self.loop.moment(wz, rate, abs(vx) + abs(wz) > 0.01, dt) * up
        if m.any():
            self._physx.apply_torque(self._stage, self._body, tuple(m.tolist()))

    def reset(self) -> None:
        self._cmd = (0.0, 0.0)
        self.loop.reset()

    def close(self) -> None:
        self._manager.deregister_callback(self._cb)
