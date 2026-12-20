"""Render the docs / README hero image: every robot together in one world, movie-poster style.

    pixi run tools/run_isaac.sh tools/render_hero.py [--world w3_foothills_morning] [--out docs/assets/hero.jpg]

The robots are spawned in a tight V facing a low, wide camera, then physics runs for a few seconds so the
wheeled robots settle on the terrain and the dogs stand on their own locomotion policies (zero command).
The timeline is then paused and the frame is path traced and colour graded.

Physics runs at 1000 Hz; each dog's policy is ticked at its training rate (every 5th step = 200 Hz).
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "ros2_ws" / "src" / "anytraverse_sim_eval"), str(REPO / "isaac")]

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--world", default="w3_foothills_morning")
ap.add_argument("--anchor", default="s1", help="spawn point the group stands near")
ap.add_argument("--ahead", type=float, default=8.0, help="m from the anchor along its heading to the group centre")
ap.add_argument("--settle", type=float, default=4.0, help="sim seconds of physics before the shot")
ap.add_argument("--spp", type=int, default=256, help="path-tracing samples per pixel")
ap.add_argument("--out", type=Path, default=REPO / "docs" / "assets" / "hero.jpg")
a = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

W, H = 2400, 1000
app = SimulationApp({"headless": True, "width": W, "height": H})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402

app_utils.enable_extension("isaacsim.pip.onnx")
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402
from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager  # noqa: E402
from isaacsim.robot.policy.examples import PolicyArtifact, RobotPolicyRunner, get_go2_spec  # noqa: E402
from PIL import Image, ImageEnhance  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

from anytraverse_sim_eval.world import Pose2D, Robot, World  # noqa: E402
from leapp_policy import LeappRunner  # noqa: E402

PHYSICS_HZ = 1000
# (robot, right m, depth m) in the camera's frame: Warthog looming at the back, wheeled on the flanks, dogs inside up front
LINEUP = [("warthog", 0.0, 4.1), ("husky", -2.0, 3.0), ("scout_v2", 2.05, 3.0), ("go2", -0.82, 2.0), ("go1", 1.0, 2.2)]
CAM_HEIGHT, FOCAL_MM, APERTURE_MM = 0.22, 18.0, 36.0
LOOK_HEIGHT = 0.85                     # m above the ground at the group centre
CAM_DEPTH = 3.8                         # m from the group centre to the camera


def go2_spec():
    """Same spec as isaac/quadruped_controller.py, without its ROS import."""
    d = REPO / "assets" / "policies" / "go2_offroad"
    sha = (REPO / "isaac" / "quadruped_controller.py").read_text().split('GO2_OFFROAD_SHA256 = "')[1].split('"')[0]
    art = PolicyArtifact.from_files(str(d / "policy.pt"), str(d / "env.yaml"), str(d / "IO_descriptors.yaml"),
                                    model_sha256=sha)
    return get_go2_spec(name="go2_offroad_blind", engines={"physx": art})


import yaml  # noqa: E402

SPECS = yaml.safe_load((REPO / "tools" / "robots" / "specs.yaml").read_text())["robots"]
world = World(a.world)
omni.usd.get_context().open_stage(str(world.usdz))
for _ in range(60):
    app.update()
st = omni.usd.get_context().get_stage()
timeline = omni.timeline.get_timeline_interface()

anchor = world.point(a.anchor)
fx, fy = math.cos(anchor.yaw), math.sin(anchor.yaw)        # from the group towards the camera
rx, ry = -fy, fx                                           # camera's right: (-f) x z
gx, gy = anchor.x + a.ahead * fx, anchor.y + a.ahead * fy  # group centre
ex, ey = gx + CAM_DEPTH * fx, gy + CAM_DEPTH * fy
eye = Gf.Vec3d(ex, ey, world.ground(ex, ey) + CAM_HEIGHT)


def yaw_quat(yaw: float) -> Gf.Quatd:
    return Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)).GetQuat()


runners: list[list] = []   # [policy runner, physics steps per policy tick, started]
for name, right, depth in LINEUP:
    robot = Robot(name)
    x, y = ex - depth * fx + right * rx, ey - depth * fy + right * ry
    yaw = math.atan2(ey - y, ex - x)                       # face the camera
    z = world.spawn_height(Pose2D(x, y, 0.0, yaw), robot, clearance=0.03)
    path = f"/World/Hero_{name}"
    prim = st.DefinePrim(path, "Xform")
    prim.GetReferences().AddReference(str(robot.usd))
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(yaw_quat(yaw))
    for p in Usd.PrimRange(prim):                          # no ROS here: switch the robot's ROS 2 graph off
        if p.GetName() == "ROS2":
            p.SetActive(False)
    if robot.meta.get("kind") == "legged":
        q = yaw_quat(yaw)
        pose = {"position": [x, y, z], "orientation": [q.GetReal(), *q.GetImaginary()]}
        if name == "go1":
            runner = LeappRunner(REPO / "assets" / "policies" / SPECS[name]["policy"], path, 200.0, **pose)
        else:
            runner = RobotPolicyRunner(go2_spec(), prim_path=path, **pose)
        runner.spawn()
        runners.append([runner, round(PHYSICS_HZ * runner.physics_dt), False])
    print(f"[hero] {name} at ({x:.1f}, {y:.1f}, {z:.2f})", flush=True)

for p in st.Traverse():
    if p.IsA(UsdPhysics.Scene):
        SimulationManager.set_physics_dt(1.0 / PHYSICS_HZ, physics_scene=str(p.GetPath()))
RenderingManager.set_dt(1.0 / 50.0)
tick = 0


def on_physics(_dt: float, _ctx: object) -> None:
    global tick
    tick += 1
    for r in runners:
        runner, every, started = r
        if tick % every:
            continue
        if runner.articulation is None and isinstance(runner, LeappRunner):
            runner.connect()
        if runner.articulation is None or not runner.articulation.is_physics_tensor_entity_valid():
            continue
        if started:
            runner.step(runner.physics_dt, [0.0, 0.0, 0.0])
        else:
            runner.restart_from_default_state([0.0, 0.0, 0.0])
            r[2] = True


cb = SimulationManager.register_callback(on_physics, IsaacEvents.POST_PHYSICS_STEP)
timeline.play()
for _ in range(int(a.settle * 50)):
    app.update()
timeline.pause()
for name, _, _ in LINEUP:
    m = UsdGeom.Xformable(st.GetPrimAtPath(f"/World/Hero_{name}")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    print(f"[hero] settled {name}: root z {m.ExtractTranslation()[2]:.2f}", flush=True)
print(f"[hero] physics ticks {tick}", flush=True)

# camera prim with an explicit look-at (USD cameras look down -z with +y up)
target = Gf.Vec3d(gx, gy, world.ground(gx, gy) + LOOK_HEIGHT)
cam = UsdGeom.Camera.Define(st, "/World/HeroCam")
cam.CreateFocalLengthAttr(FOCAL_MM)
cam.CreateHorizontalApertureAttr(APERTURE_MM)
cam.CreateVerticalApertureAttr(APERTURE_MM * H / W)
cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 2000.0))
cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())

fill_pos = eye + Gf.Vec3d(fx, fy, 0) * 2.5 + Gf.Vec3d(0, 0, 2.2)
fill = UsdLux.RectLight.Define(st, "/World/HeroFill")
fill.CreateWidthAttr(3.0)
fill.CreateHeightAttr(2.0)
fill.CreateIntensityAttr(14000.0)
fill.CreateColorAttr(Gf.Vec3f(1.0, 0.92, 0.82))                 # warm
fill.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(fill_pos, target, Gf.Vec3d(0, 0, 1)).GetInverse())

s = carb.settings.get_settings()
s.set("/rtx/rendermode", "PathTracing")
s.set("/rtx/pathtracing/spp", 16)
s.set("/rtx/pathtracing/totalSpp", a.spp)
s.set("/rtx/pathtracing/optixDenoiser/enabled", True)
rp = rep.create.render_product("/World/HeroCam", (W, H))
ann = rep.AnnotatorRegistry.get_annotator("rgb")
ann.attach(rp)
for _ in range(60):
    app.update()
rep.orchestrator.step(rt_subframes=max(1, a.spp // 16))
img = np.asarray(ann.get_data())[..., :3].astype(np.float32) / 255.0

# grade: contrast, teal shadows / warm highlights, fuller colour, vignette
lum = img @ np.array([0.2126, 0.7152, 0.0722], np.float32)
img = img + (img - img.mean()) * 0.12
shadow, high = np.clip(1 - lum * 2, 0, 1)[..., None], np.clip(lum * 2 - 1, 0, 1)[..., None]
img = img + shadow * np.array([-0.03, 0.01, 0.04]) + high * np.array([0.05, 0.02, -0.04])
yy, xx = np.mgrid[0:H, 0:W]
rad = np.sqrt(((xx - W / 2) / (W / 2)) ** 2 + ((yy - H / 2) / (H / 1.6)) ** 2)
img *= (1 - 0.6 * np.clip(rad - 0.5, 0, 1) ** 1.4)[..., None]
out = ImageEnhance.Color(Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8))).enhance(1.1)
a.out.parent.mkdir(parents=True, exist_ok=True)
out.save(a.out, quality=90)
print(f"[hero] -> {a.out} ({a.out.stat().st_size / 1e6:.1f} MB)", flush=True)
SimulationManager.deregister_callback(cb)
timeline.stop()
app.close()
