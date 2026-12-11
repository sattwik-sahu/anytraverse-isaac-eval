"""Headless Isaac Sim 6.2 app for AnyTraverse evaluations. Started by the orchestrator through tools/run_isaac.sh.

    tools/run_isaac.sh isaac/eval_app.py [--physics-hz 60] [--render-hz 20] [--gui]

It starts with an empty stage and only provides services; the orchestrator drives it over ROS 2 (Zenoh):
  * isaacsim.ros2.sim_control (simulation_interfaces): /load_world, /spawn_entities, /set_simulation_state, ...
  * /eval/reset_robot  (simulation_interfaces/srv/SetEntityState): teleport a spawned robot to a pose with zero
    velocity. Needed because /set_entity_state cannot move articulations (see docs/PRD.md, spike findings).
When a robot USD built by tools/build_robot_usd.py appears on the stage (customData "anytraverse:robot") the app
  * applies the physics/render rates to the world's physics scene,
  * adds a chase camera that follows the robot and publishes /<robot>/follow_cam/{image_raw,camera_info},
  * (legged robots) attaches the cmd_vel -> locomotion policy controller (isaac/quadruped_controller.py).

Performance: physics runs at --physics-hz; the app (render + ROS publishers) runs at --render-hz, capped at real time,
so every app frame renders once and steps physics physics_hz / render_hz times. RTX is set to real-time ray-traced
lighting with the expensive effects off (see RENDER_SETTINGS).
"""

from __future__ import annotations

import argparse
import math
import queue
import sys
import threading
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--physics-hz", type=float, default=60.0)
ap.add_argument("--render-hz", type=float, default=20.0)
ap.add_argument("--follow-res", default="640x480")
ap.add_argument("--follow-distance", type=float, default=2.0, help="m behind the robot, plus 1.5x its size")
ap.add_argument("--gui", action="store_true", help="debug only: open the Isaac Sim window")
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({
    "headless": not args.gui,
    "renderer": "RaytracedLighting",
    "anti_aliasing": 0,
    "width": 640, "height": 480,           # the (unused) default viewport stays small
    "hide_ui": True,
})

import carb  # noqa: E402

# Expensive RTX effects off; the cameras still see lit, textured geometry (what AnyTraverse needs).
RENDER_SETTINGS = {
    "/rtx/rendermode": "RaytracedLighting",
    "/rtx/post/dlss/execMode": 0,                       # DLSS "performance"
    "/rtx/post/aa/op": 0,
    "/rtx/reflections/enabled": False,
    "/rtx/translucency/enabled": False,
    "/rtx/ambientOcclusion/enabled": False,
    "/rtx/indirectDiffuse/enabled": False,
    "/rtx/raytracing/subsurface/enabled": False,
    "/rtx/post/motionblur/enabled": False,
    "/rtx/post/dof/enabled": False,
    "/rtx/post/lensFlares/enabled": False,
    "/rtx/post/bloom/enabled": False,
    "/rtx/shadows/enabled": True,
    "/rtx/directLighting/sampledLighting/enabled": True,
    "/rtx-transient/resourcemanager/texturestreaming/memoryBudget": 0.4,
    "/app/runLoops/main/rateLimitEnabled": True,        # never faster than real time
    "/app/runLoops/main/rateLimitFrequency": int(args.render_hz),
    "/persistent/simulation/minFrameRate": int(args.render_hz),
    "/crashreporter/enabled": False,                    # do not upload minidumps to NVIDIA
    "/app/viewport/updates/enabled": False,
}
settings = carb.settings.get_settings()
for k, v in RENDER_SETTINGS.items():
    settings.set(k, v)

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402

for ext in ("isaacsim.ros2.bridge", "isaacsim.ros2.sim_control", "isaacsim.robot.wheeled_robots",
            "isaacsim.sensors.experimental.rtx", "isaacsim.core.nodes", "isaacsim.core.rendering_manager",
            "isaacsim.core.simulation_manager"):
    app_utils.enable_extension(ext)
app.update()

import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

sys.path.insert(0, str(Path(__file__).parent))


def log(*a: object) -> None:
    print("[eval_app]", *a, flush=True)


timeline = omni.timeline.get_timeline_interface()


def apply_rates(stage: Usd.Stage, physics: bool = True, physics_hz: float | None = None) -> None:
    """Physics at physics_hz (legged: the policy's training rate); each app frame (render + ROS tick) advances a
    fixed 1/render_hz of sim time."""
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.core.simulation_manager import SimulationManager

    for p in stage.Traverse() if physics else ():       # physics dt can only change while stopped
        if p.IsA(UsdPhysics.Scene):
            SimulationManager.set_physics_dt(1.0 / (physics_hz or args.physics_hz), physics_scene=str(p.GetPath()))
    RenderingManager.set_dt(1.0 / args.render_hz)


# ------------------------------------------------------------------ ROS 2: /eval/reset_robot
import rclpy  # noqa: E402  (Isaac's internal Jazzy rclpy, loaded by the bridge)
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from simulation_interfaces.msg import Result  # noqa: E402
from simulation_interfaces.srv import SetEntityState  # noqa: E402

if not rclpy.ok():
    rclpy.init()
node = rclpy.create_node("eval_app")
requests: queue.Queue = queue.Queue()


def on_reset(req: SetEntityState.Request, res: SetEntityState.Response) -> SetEntityState.Response:
    """Hand the request to the main (render/physics) thread and wait for it to be applied."""
    done = threading.Event()
    box: dict = {}
    requests.put((req, done, box))
    if not done.wait(30.0):
        res.result = Result(result=Result.RESULT_OPERATION_FAILED, error_message="timeout in main thread")
    else:
        res.result = box["result"]
    return res


node.create_service(SetEntityState, "/eval/reset_robot", on_reset)
executor = SingleThreadedExecutor()
executor.add_node(node)
threading.Thread(target=executor.spin, daemon=True).start()


def teleport(req: SetEntityState.Request) -> Result:
    """Teleport the articulation under req.entity to req.state.pose with zero velocities (main thread only)."""
    from isaacsim.core.experimental.prims import Articulation

    stage = omni.usd.get_context().get_stage()
    root = stage.GetPrimAtPath(req.entity)
    if not root.IsValid():
        return Result(result=Result.RESULT_NOT_FOUND, error_message=f"{req.entity} not found")
    art_path = next((str(p.GetPath()) for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)), None)
    if art_path is None:
        return Result(result=Result.RESULT_OPERATION_FAILED, error_message="no articulation under entity")
    p, q = req.state.pose.position, req.state.pose.orientation
    art = Articulation(art_path)
    art.set_world_poses(positions=[[p.x, p.y, p.z]], orientations=[[q.w, q.x, q.y, q.z]])
    art.set_velocities(linear_velocities=[[0.0, 0.0, 0.0]], angular_velocities=[[0.0, 0.0, 0.0]])
    art.set_dof_velocities(np.zeros((1, art.num_dofs)))
    if robot is not None and robot.controller is not None:
        robot.controller.reset()
    log(f"teleported {art_path} to ({p.x:.2f}, {p.y:.2f}, {p.z:.2f})")
    return Result(result=Result.RESULT_OK)


# ------------------------------------------------------------------ robot discovery + chase camera
class Robot:
    """A spawned evaluation robot (built by tools/build_robot_usd.py) and the per-robot app features."""

    def __init__(self, prim: Usd.Prim, info: dict) -> None:
        from isaacsim.core.experimental.prims import Articulation

        self.prim, self.info, self.name = prim, info, info["name"]
        self.controller = None
        stage = prim.GetStage()
        if info.get("kind") == "legged":
            # The policy runner authors drive/body properties before physics starts: stop, set up, play again.
            from quadruped_controller import QuadrupedController

            was_playing = timeline.is_playing()
            if was_playing:
                timeline.stop()
                app.update()
            m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            t, q = m.ExtractTranslation(), m.ExtractRotationQuat()
            self.controller = QuadrupedController(str(prim.GetPath()), info, node, list(t),
                                                  [q.GetReal(), *q.GetImaginary()])
            apply_rates(stage, physics_hz=self.controller.physics_hz)
            log(f"{self.name}: {info.get('policy')} locomotion policy, physics {self.controller.physics_hz:.0f} Hz")
            if was_playing:
                timeline.play()
                app.update()
        self.art = Articulation(info_articulation(prim, info))
        for old in ("/World/FollowCamGraph", "/World/FollowCam"):   # leftovers of a failed attempt
            stage.RemovePrim(old)
        rng = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]).ComputeWorldBound(prim)
        self.size = max(0.5, float(max(rng.ComputeAlignedRange().GetSize()[:2])))
        self.cam_path = "/World/FollowCam"
        cam = UsdGeom.Camera.Define(stage, self.cam_path)
        cam.CreateFocalLengthAttr(14.0)
        cam.CreateHorizontalApertureAttr(20.955)
        w, h = (int(v) for v in args.follow_res.split("x"))
        cam.CreateVerticalApertureAttr(20.955 * h / w)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 300.0))
        self.xf = UsdGeom.Xformable(cam)
        self.xf.ClearXformOpOrder()
        self.t_op = self.xf.AddTranslateOp()
        self.r_op = self.xf.AddOrientOp()
        self.eye = None
        og.Controller.edit(
            {"graph_path": "/World/FollowCamGraph", "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    ("Tick", "omni.graph.action.OnPlaybackTick"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("RP", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                    ("Img", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                    ("Info", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
                ],
                og.Controller.Keys.SET_VALUES: [
                    ("RP.inputs:cameraPrim", [Sdf.Path(self.cam_path)]),
                    ("RP.inputs:width", w), ("RP.inputs:height", h),
                    ("Img.inputs:topicName", "follow_cam/image_raw"), ("Img.inputs:type", "rgb"),
                    ("Img.inputs:frameId", "follow_cam"), ("Img.inputs:nodeNamespace", self.name),
                    ("Info.inputs:topicName", "follow_cam/camera_info"), ("Info.inputs:frameId", "follow_cam"),
                    ("Info.inputs:nodeNamespace", self.name),
                ],
                og.Controller.Keys.CONNECT: [
                    ("Tick.outputs:tick", "RP.inputs:execIn"),
                    ("RP.outputs:execOut", "Img.inputs:execIn"), ("RP.outputs:execOut", "Info.inputs:execIn"),
                    ("RP.outputs:renderProductPath", "Img.inputs:renderProductPath"),
                    ("RP.outputs:renderProductPath", "Info.inputs:renderProductPath"),
                    ("Context.outputs:context", "Img.inputs:context"), ("Context.outputs:context", "Info.inputs:context"),
                ],
            },
        )
        log(f"robot {self.name} ({info.get('kind')}) ready, follow cam on /{self.name}/follow_cam/image_raw")

    def update(self, dt: float) -> None:
        """Move the chase camera: behind and above the robot along its heading, smoothed like a game camera."""
        pos, quat = self.art.get_world_poses()
        p = np.asarray(pos.numpy() if hasattr(pos, "numpy") else pos)[0]
        w, x, y, z = np.asarray(quat.numpy() if hasattr(quat, "numpy") else quat)[0]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        d = args.follow_distance + 1.5 * self.size
        target_eye = p + np.array([-d * math.cos(yaw), -d * math.sin(yaw), 0.45 * d])
        a = 1.0 - math.exp(-dt / 0.35)                      # first-order lag, ~0.35 s
        self.eye = target_eye if self.eye is None or np.linalg.norm(self.eye - target_eye) > 5 * d else \
            self.eye + a * (target_eye - self.eye)
        look = p + np.array([0.0, 0.0, 0.3 * self.size])
        m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*self.eye), Gf.Vec3d(*look), Gf.Vec3d(0, 0, 1)).GetInverse()
        self.t_op.Set(Gf.Vec3d(*self.eye))
        self.r_op.Set(Gf.Quatf(m.ExtractRotationQuat()))


def info_articulation(prim: Usd.Prim, info: dict) -> str:
    """Path of the articulation root inside a robot prim (the stored path is relative to the robot's own file)."""
    return next(str(p.GetPath()) for p in Usd.PrimRange(prim) if p.HasAPI(UsdPhysics.ArticulationRootAPI))


def find_robot(stage: Usd.Stage) -> Robot | None:
    world = stage.GetPrimAtPath("/World")
    for p in (world.GetChildren() if world.IsValid() else stage.GetPseudoRoot().GetChildren()):
        info = p.GetCustomDataByKey("anytraverse:robot")
        if info:
            return Robot(p, dict(info))
    return None


# ------------------------------------------------------------------ main loop
robot: Robot | None = None
stage_id = None
log(f"ready (physics {args.physics_hz:.0f} Hz, render/ROS {args.render_hz:.0f} Hz)")
n, t0 = 0, time.time()
while app.is_running():
    app.update()
    ctx = omni.usd.get_context()
    stage = ctx.get_stage()
    if stage is None:
        continue
    if id(stage) != stage_id or ctx.get_stage_url() != getattr(app, "_eval_url", None):   # new world loaded
        stage_id, app._eval_url, robot = id(stage), ctx.get_stage_url(), None
        apply_rates(stage)
    if robot is None and timeline.is_playing() and n % 10 == 0:
        try:
            robot = find_robot(stage)
            if robot is not None:
                apply_rates(stage, physics=False)   # render dt again (stage composition may have reset it)
                robot.eye = None
        except Exception as e:  # articulation not initialised yet; retry next time
            carb.log_warn(f"robot setup deferred: {e}")
            robot = None
    while not requests.empty():
        req, done, box = requests.get()
        try:
            box["result"] = teleport(req)
        except Exception as e:
            box["result"] = Result(result=Result.RESULT_OPERATION_FAILED, error_message=str(e))
        done.set()
    if robot is not None and timeline.is_playing():
        dt = 1.0 / args.render_hz
        robot.update(dt)        # legged controllers run in their own physics-step callback
    n += 1
    if n % 600 == 0:
        log(f"{n / (time.time() - t0):.1f} app fps (target {args.render_hz:.0f})")
        n, t0 = 0, time.time()

executor.shutdown()
app.close()
