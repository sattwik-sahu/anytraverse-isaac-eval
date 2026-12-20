"""Replay camera and robot poses in a world and save picture, depth and robot mask per frame (step 2 of render_run_video.py).

    tools/run_isaac.sh tools/render_run_depth.py --world W --robot R --poses poses.npz

Nothing is simulated: the timeline stays stopped, every robot link is put where the bag says it was.
Writes rgb/<frame>.jpg, depth.npy (float16, m) and robot.npy (uint8) next to the poses file.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2_ws" / "src" / "anytraverse_sim_eval"))

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--world", required=True)
ap.add_argument("--robot", required=True)
ap.add_argument("--poses", type=Path, required=True)
a = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

W, H = 1920, 1080
app = SimulationApp({"headless": True, "width": W, "height": H})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

from anytraverse_sim_eval.world import Robot, World  # noqa: E402

# unlike in an evaluation there is no frame rate to keep: indirect light, occlusion and reflections on, full resolution
settings = carb.settings.get_settings()
for key, value in {"/rtx/rendermode": "RaytracedLighting", "/rtx/post/aa/op": 4, "/rtx/reflections/enabled": True,
                   "/rtx/ambientOcclusion/enabled": True, "/rtx/indirectDiffuse/enabled": True,
                   "/rtx/translucency/enabled": True, "/rtx/directLighting/sampledLighting/enabled": True,
                   "/rtx/post/motionblur/enabled": False, "/rtx/post/dof/enabled": False}.items():
    settings.set(key, value)

data = np.load(a.poses)
cams, names, links = data["cams"], [str(n) for n in data["names"]], data["links"]
omni.usd.get_context().open_stage(str(World(a.world).usdz))
for _ in range(60):
    app.update()
stage = omni.usd.get_context().get_stage()
prim = stage.DefinePrim("/World/ReplayRobot", "Xform")
prim.GetReferences().AddReference(str(Robot(a.robot).usd))
for p in Usd.PrimRange(prim):
    if p.GetName() == "ROS2":
        p.SetActive(False)
rep.functional.modify.semantics(prim, {"class": "replay_robot"}, mode="add")

bodies, missing = [], []                                # parents before children
for p in Usd.PrimRange(prim):
    if not p.HasAPI(UsdPhysics.RigidBodyAPI):
        continue
    frame = p.GetName() if p.GetName() in names else "base_link" if not bodies else None
    if frame is None:
        missing.append(p.GetName())
        continue
    xf = UsdGeom.Xformable(p)
    xf.ClearXformOpOrder()
    bodies.append((p, xf.AddTransformOp(opSuffix="replay"), names.index(frame)))
print(f"[depth] {len(bodies)} links, no pose for {missing}", flush=True)

cam = UsdGeom.Camera.Define(stage, "/World/ReplayCam")  # same optics as the follow camera in isaac/eval_app.py
cam.CreateFocalLengthAttr(14.0)
cam.CreateHorizontalApertureAttr(20.955)
cam.CreateVerticalApertureAttr(20.955 * H / W)
cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 300.0))
cam_op = cam.AddTransformOp()
rp = rep.create.render_product("/World/ReplayCam", (W, H))
depth_ann = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
sem_ann = rep.AnnotatorRegistry.get_annotator("semantic_segmentation", init_params={"colorize": False})
rgb_ann = rep.AnnotatorRegistry.get_annotator("rgb")
rgb_ann.attach(rp)
depth_ann.attach(rp)
sem_ann.attach(rp)
rep.orchestrator.set_capture_on_play(False)

n = len(cams)
depth = np.lib.format.open_memmap(a.poses.with_name("depth.npy"), "w+", np.float16, (n, H, W))
mask = np.lib.format.open_memmap(a.poses.with_name("robot.tmp.npy"), "w+", np.uint8, (n, H, W))
(a.poses.with_name("rgb")).mkdir(exist_ok=True)
usd_from_optical = np.diag([1.0, -1.0, -1.0, 1.0])
for k in range(n):
    cam_op.Set(Gf.Matrix4d((cams[k] @ usd_from_optical).T.tolist()))
    for p, op, i in bodies:
        parent = UsdGeom.XformCache().GetLocalToWorldTransform(p.GetParent())
        op.Set(Gf.Matrix4d(links[k, i].T.tolist()) * parent.GetInverse())
    rep.orchestrator.step(rt_subframes=40 if k == 0 or n < 20 else 2, delta_time=0.0)
    Image.fromarray(np.asarray(rgb_ann.get_data())[..., :3]).save(a.poses.with_name("rgb") / f"{k:05d}.jpg", quality=96,
                                                                  subsampling=0)
    d = np.asarray(depth_ann.get_data()).reshape(H, W)
    depth[k] = np.where(np.isfinite(d) & (d < 1000), d, 0)
    sem = sem_ann.get_data()
    ids = [int(i) for i, lab in sem["info"]["idToLabels"].items() if "replay_robot" in str(lab)]
    mask[k] = np.isin(np.asarray(sem["data"]).reshape(H, W), ids)
    if k % 200 == 0:
        print(f"[depth] {k}/{n}, robot pixels {int(mask[k].sum())}", flush=True)
depth.flush()
mask.flush()
a.poses.with_name("robot.tmp.npy").rename(a.poses.with_name("robot.npy"))   # last: its presence means the replay is complete
print("[depth] done", flush=True)
app.close()
