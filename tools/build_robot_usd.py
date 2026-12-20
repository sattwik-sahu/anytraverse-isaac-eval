"""Step 2 of a robot build (Isaac Sim python): base URDF -> evaluation-ready robot USD + final URDF.

    pixi run -e robots tools/run_isaac.sh tools/build_robot_usd.py <robot>

Adapted from offroad-isaac-worlds/tools/robot_ros2_setup.py. Output, under
assets/robots/share/anytraverse_sim_robots/<robot>/:

  usd/<robot>/...          the URDF importer's output (untouched)
  usd/<robot>_eval.usda    a small layer referencing it and adding:
      sensors  camera_link -> camera_optical_frame -> sensor   (OAK-D Pro W optics, default 640x480, HFOV 95 deg)
               lidar_link                                     (Ouster OS1-32 RTX lidar)
      ROS2     OmniGraph ticking on play:
               /clock                       rosgraph_msgs/Clock        (here, not in the app: /load_world wipes the stage)
               /odom, /tf  odom -> base     nav_msgs/Odometry + TF     (ground truth)
               /<robot>/cmd_vel             geometry_msgs/Twist -> differential drive (wheeled only)
               /<robot>/joint_states
               /<robot>/camera/image_raw, /<robot>/camera/camera_info   (frame camera_optical_frame, REP 103)
               /<robot>/lidar/points        sensor_msgs/PointCloud2    (frame lidar_link)
  urdf/<robot>.urdf        base URDF + the three sensor frames. robot_state_publisher publishes every link/sensor
                           frame from it (fed by /<robot>/joint_states); Isaac publishes only odom -> base_link.

Legged robots (Go1, Go2; `kind: legged`): the wrapper references NVIDIA's Isaac asset USD by URL (downloaded and
cached at run time, never committed), gets the same sensors and graph minus the differential drive (their cmd_vel ->
locomotion policy runs in isaac/quadruped_controller.py), and a minimal URDF (body box + sensor frames).
"""

from __future__ import annotations

import argparse
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
PKG = "anytraverse_sim_robots"
PKG_DIR = REPO / "assets" / "robots" / "share" / PKG

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("robot")
args = ap.parse_args()

specs = yaml.safe_load((REPO / "tools" / "robots" / "specs.yaml").read_text())
spec = specs["robots"][args.robot]
cam_cfg = {**specs["defaults"]["camera"], **spec.get("camera", {})}
lid_cfg = {**specs["defaults"]["lidar"], **spec.get("lidar", {})}
NAME = args.robot
OUT = PKG_DIR / NAME

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402

for ext in ("isaacsim.ros2.bridge", "isaacsim.robot.wheeled_robots", "isaacsim.sensors.experimental.rtx",
            "isaacsim.asset.importer.urdf"):
    app_utils.enable_extension(ext)
app.update()

import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402


def log(*a: object) -> None:
    print(f"[build-robot:{NAME}]", *a, flush=True)


LEGGED = spec["kind"] == "legged"
REMOTE = "usd" in spec                 # an Isaac asset referenced by URL; everything else is imported from a URDF
base_urdf = OUT / "urdf" / f"{NAME}_base.urdf"
usd_dir = OUT / "usd"
usd_dir.mkdir(parents=True, exist_ok=True)
out = usd_dir / f"{NAME}_eval.usda"

# ------------------------------------------------------------------ 1. robot USD: URDF import (wheeled) / Isaac asset (legged)
if REMOTE:
    from isaacsim.storage.native import get_assets_root_path  # noqa: E402

    src = get_assets_root_path() + spec["usd"]               # URL: referenced, not copied
    log(f"legged: referencing {src}")
else:
    import shutil

    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig  # noqa: E402

    for old in usd_dir.glob(f"{NAME}_base*"):   # the importer writes <name>_base_1/ next to an old import
        shutil.rmtree(old)
    importer = URDFImporter()
    importer.config = URDFImporterConfig(
        urdf_path=str(base_urdf),
        usd_path=str(usd_dir),
        merge_fixed_joints=True,        # base_link becomes the rigid root; fixed frames come from the URDF via rsp
        collision_type="Convex Hull",
        fix_base=False,
        ros_package_paths=[{"name": PKG, "path": str(PKG_DIR)}],
        **({} if LEGGED else dict(          # legged: isaac/quadruped_controller.py sets the policy's gains
            joint_target_type={".*wheel.*": "velocity"},
            override_joint_stiffness={".*wheel.*": 0.0},
            override_joint_damping={".*wheel.*": 1.0e4})),
    )
    src = Path(importer.import_urdf())
    log(f"imported {src.relative_to(REPO)}")

# ------------------------------------------------------------------ 2. wrapper layer referencing the import
src_stage = Usd.Stage.Open(str(src))
dp = src_stage.GetDefaultPrim()
layer = Sdf.Layer.CreateNew(str(out)) if not out.exists() else Sdf.Layer.FindOrOpen(str(out))
layer.Clear()
st = Usd.Stage.Open(layer)
UsdGeom.SetStageMetersPerUnit(st, UsdGeom.GetStageMetersPerUnit(src_stage))
UsdGeom.SetStageUpAxis(st, UsdGeom.GetStageUpAxis(src_stage))
UsdPhysics.SetStageKilogramsPerUnit(st, UsdPhysics.GetStageKilogramsPerUnit(src_stage))
root = st.DefinePrim(f"/{NAME if REMOTE else dp.GetName()}", dp.GetTypeName() or "Xform")
root.GetReferences().AddReference(src if REMOTE else os.path.relpath(src, out.parent))
st.SetDefaultPrim(root)
vs = root.GetVariantSets()
if "Physics" in vs.GetNames() and not vs.GetVariantSet("Physics").GetVariantSelection():
    vs.GetVariantSet("Physics").SetVariantSelection("physx")   # 6.x importers: no default physics variant
layer.Save()

ctx = omni.usd.get_context()
ctx.open_stage(str(out))
while ctx.get_stage_loading_status()[2] > 0:
    app.update()
st = ctx.get_stage()
root = st.GetDefaultPrim()

# ------------------------------------------------------------------ 3. articulation, chassis, wheels
art = next((p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)), None)
if art is None:
    raise SystemExit("no ArticulationRootAPI in the robot")
bodies = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
joints = [p for p in Usd.PrimRange(root) if p.IsA(UsdPhysics.RevoluteJoint)]


def body(j: Usd.Prim, k: int) -> Usd.Prim | None:
    rel = UsdPhysics.Joint(j).GetBody1Rel() if k == 1 else UsdPhysics.Joint(j).GetBody0Rel()
    t = rel.GetTargets()
    return st.GetPrimAtPath(t[0]) if t else None


wheel_j = [j for j in joints if body(j, 1) is not None and "wheel" in body(j, 1).GetName().lower()]
if not wheel_j and not LEGGED:
    raise SystemExit(f"no wheel joints (joints: {[j.GetName() for j in joints]})")
base_body = spec.get("base_body", "base_link")
chassis = next((b for b in bodies if b.GetName() == base_body), None)
if chassis is None:
    raise SystemExit(f"no rigid {base_body} (bodies: {[b.GetName() for b in bodies]})")
BASE = "base_link"                     # TF / ROS frame name of the chassis body, for every robot
xfc = UsdGeom.XformCache()
cinv = xfc.GetLocalToWorldTransform(chassis).GetInverse()


def local(p: Usd.Prim) -> np.ndarray:
    return np.array(cinv.Transform(xfc.GetLocalToWorldTransform(p).ExtractTranslation()))


left, right = [], []
for j in wheel_j:
    n, y = body(j, 1).GetName().lower(), local(body(j, 1))[1]
    (left if ("left" in n or ("right" not in n and y > 0)) else right).append(j)
left.sort(key=lambda j: -local(body(j, 1))[0])
right.sort(key=lambda j: -local(body(j, 1))[0])
bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
wr = track = 0.0
if not LEGGED:
    wr = float(np.sort(np.array(bbc.ComputeWorldBound(body(left[0], 1)).ComputeAlignedRange().GetSize()))[-1] / 2)
    track = float(abs(np.mean([local(body(j, 1))[1] for j in left]) - np.mean([local(body(j, 1))[1] for j in right])))
log(f"articulation {art.GetPath()}, base {chassis.GetPath()}, wheels L{[j.GetName() for j in left]} "
    f"R{[j.GetName() for j in right]}, radius {wr:.3f} m, track {track:.3f} m")

# ------------------------------------------------------------------ 4. sensors (children of the base link)
rng = bbc.ComputeWorldBound(root).ComputeAlignedRange()
lo, hi = cinv.Transform(rng.GetMin()), cinv.Transform(rng.GetMax())
front_x, top_z = max(lo[0], hi[0]), max(lo[2], hi[2])
S = str(chassis.GetPath())


def xform(path: str, xyz: tuple[float, float, float], rot: Gf.Rotation | None = None) -> UsdGeom.Xform:
    x = UsdGeom.Xform.Define(st, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    if rot is not None:
        x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(rot.GetQuat())
    return x


# camera_link: body convention (x fwd, z up), pitched down by pitch_deg (positive rotation about +y)
cam_xyz = (float(front_x) - cam_cfg["inset_m"], 0.0, float(top_z) + cam_cfg["height_m"])
pitch = math.radians(cam_cfg["pitch_deg"])
xform(f"{S}/camera_link", cam_xyz, Gf.Rotation(Gf.Vec3d(0, 1, 0), cam_cfg["pitch_deg"]))
# camera_optical_frame: REP 103 (z fwd, x right, y down) = rotate body frame by rpy(-90, 0, -90)
#   columns in body coords: x_opt=(0,-1,0), y_opt=(0,0,-1), z_opt=(1,0,0)  ->  quat (w,x,y,z)=(0.5,-0.5,0.5,-0.5)
R_opt = Gf.Rotation(Gf.Quatd(0.5, -0.5, 0.5, -0.5))
xform(f"{S}/camera_link/camera_optical_frame", (0.0, 0.0, 0.0), R_opt)
# USD camera looks along its -z with +y up: 180 deg about x from the optical frame
cam = UsdGeom.Camera.Define(st, f"{S}/camera_link/camera_optical_frame/sensor")
w_px, h_px, hfov = int(cam_cfg["width"]), int(cam_cfg["height"]), math.radians(cam_cfg["hfov_deg"])
ha = 20.955
cam.CreateHorizontalApertureAttr(ha)
cam.CreateVerticalApertureAttr(ha * h_px / w_px)                    # square pixels
cam.CreateFocalLengthAttr(ha / (2.0 * math.tan(hfov / 2.0)))
cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 150.0))
UsdGeom.Xformable(cam).AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(0.0, 1.0, 0.0, 0.0))
log(f"camera at {tuple(round(v, 3) for v in cam_xyz)}, pitch {cam_cfg['pitch_deg']} deg, {w_px}x{h_px}, "
    f"HFOV {cam_cfg['hfov_deg']} deg (fx {w_px / 2 / math.tan(hfov / 2):.1f} px)")

# visible camera body: Isaac's OAK-D Pro W model (render only, its own cameras/IMU switched off). The asset's lenses
# face its -y (x across, z up), RGB lens at (0.0446, -0.0069, -0.0069), front face at y = -0.0101. Rotating 90 deg
# about z turns -y into camera_link's +x; the translation puts the RGB lens 5 mm behind camera_link, so the body
# never enters the image (near clip 5 cm).
from isaacsim.storage.native import get_assets_root_path as _assets_root  # noqa: E402

OAK_USD = _assets_root() + "/Isaac/Sensors/Luxonis/OAK-D_Pro_W_PoE/oak_d_pro_w_poe.usd"
CAM_BODY_XYZ = (-0.0151, -0.04464, 0.0069)
CAM_BOX_SIZE, CAM_BOX_XYZ = (0.031, 0.100, 0.040), (-0.0206, 0.0, -0.0096)   # same body as a box, for the URDF
holder = xform(f"{S}/camera_link/camera_body", CAM_BODY_XYZ, Gf.Rotation(Gf.Vec3d(0, 0, 1), 90.0))
oak = st.DefinePrim(f"{S}/camera_link/camera_body/oak_d_pro_w", "Xform")
oak.GetReferences().AddReference(OAK_USD)
for child in ("Camera_pseudo_depth", "Camera_rgb_imx378", "Camera_left_ov9282", "Camera_right_ov9282",
              "Imu_Sensor", "TemplateRenderProducts"):
    st.OverridePrim(f"{oak.GetPath()}/OAK_D_Pro_W_PoE/{child}").SetActive(False)

from isaacsim.sensors.experimental.rtx import Lidar  # noqa: E402

lid_xyz = (float(lid_cfg["x_m"]), 0.0, float(top_z) + lid_cfg["mast_m"])
lidar_path = f"{S}/lidar_link"
lid = Lidar.create(path=lidar_path, config=lid_cfg["config"], variant=lid_cfg["variant"], translations=[list(lid_xyz)])
lidar_rp_prim = lid.paths[0]
for _ in range(10):
    app.update()
log(f"lidar {lid_cfg['config']}:{lid_cfg['variant']} at {tuple(round(v, 3) for v in lid_xyz)}")

# visible mast from the body top to the lidar (render only: no collision, below the lidar's vertical FOV)
MAST_R = 0.02
mast_xyz = (float(lid_cfg["x_m"]), 0.0, float(top_z) + lid_cfg["mast_m"] / 2)
mast = UsdGeom.Cylinder.Define(st, f"{S}/lidar_mast")
mast.CreateRadiusAttr(MAST_R)
mast.CreateHeightAttr(float(lid_cfg["mast_m"]))
mast.CreateAxisAttr(UsdGeom.Tokens.z)
mast.CreateDisplayColorAttr([(0.08, 0.08, 0.08)])
mast.AddTranslateOp().Set(Gf.Vec3d(*mast_xyz))

# ------------------------------------------------------------------ 5. ROS 2 graph
G = f"{root.GetPath()}/ROS2"
ns = NAME
K = og.Controller.Keys
nodes = [
    ("Tick", "omni.graph.action.OnPlaybackTick"),
    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
    ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
    ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
    ("CmdVel", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
    ("Lin", "omni.graph.nodes.BreakVector3"),
    ("Ang", "omni.graph.nodes.BreakVector3"),
    ("Diff", "isaacsim.robot.wheeled_robots.DifferentialController"),
    ("Odom", "isaacsim.core.nodes.IsaacComputeOdometry"),
    ("PubOdom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
    ("PubOdomTF", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
    ("PubJoints", "isaacsim.ros2.bridge.ROS2PublishJointState"),
    ("CamRP", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
    ("CamRGB", "isaacsim.ros2.bridge.ROS2CameraHelper"),
    ("CamInfo", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
    ("LidarRP", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
    ("LidarPC", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
]
values = [
    ("Clock.inputs:topicName", "/clock"),
    ("CmdVel.inputs:topicName", "cmd_vel"), ("CmdVel.inputs:nodeNamespace", ns),
    ("Diff.inputs:wheelRadius", wr), ("Diff.inputs:wheelDistance", track),
    ("Diff.inputs:maxLinearSpeed", float(spec["max_speed"])),
    ("Diff.inputs:maxWheelSpeed", float(spec["max_speed"]) / max(wr, 1e-3) * 1.5),
    ("PubOdom.inputs:topicName", "/odom"),
    ("PubOdom.inputs:odomFrameId", "odom"), ("PubOdom.inputs:chassisFrameId", BASE),
    ("PubOdomTF.inputs:topicName", "/tf"),
    ("PubOdomTF.inputs:parentFrameId", "odom"), ("PubOdomTF.inputs:childFrameId", BASE),
    ("PubJoints.inputs:topicName", "joint_states"), ("PubJoints.inputs:nodeNamespace", ns),
    ("CamRP.inputs:width", w_px), ("CamRP.inputs:height", h_px),
    ("CamRGB.inputs:topicName", "camera/image_raw"), ("CamRGB.inputs:type", "rgb"),
    ("CamRGB.inputs:frameId", "camera_optical_frame"), ("CamRGB.inputs:nodeNamespace", ns),
    ("CamInfo.inputs:topicName", "camera/camera_info"), ("CamInfo.inputs:frameId", "camera_optical_frame"),
    ("CamInfo.inputs:nodeNamespace", ns),
    ("LidarRP.inputs:width", 1), ("LidarRP.inputs:height", 1),
    ("LidarPC.inputs:topicName", "lidar/points"), ("LidarPC.inputs:type", "point_cloud"),
    ("LidarPC.inputs:frameId", "lidar_link"), ("LidarPC.inputs:nodeNamespace", ns),
]
conns = [
    ("Tick.outputs:tick", "Clock.inputs:execIn"), ("Context.outputs:context", "Clock.inputs:context"),
    ("SimTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
    ("Tick.outputs:tick", "CmdVel.inputs:execIn"), ("Context.outputs:context", "CmdVel.inputs:context"),
    ("CmdVel.outputs:linearVelocity", "Lin.inputs:tuple"), ("CmdVel.outputs:angularVelocity", "Ang.inputs:tuple"),
    ("Tick.outputs:tick", "Diff.inputs:execIn"),
    ("Lin.outputs:x", "Diff.inputs:linearVelocity"), ("Ang.outputs:z", "Diff.inputs:angularVelocity"),
    ("Tick.outputs:tick", "Odom.inputs:execIn"),
    ("Odom.outputs:execOut", "PubOdom.inputs:execIn"), ("Context.outputs:context", "PubOdom.inputs:context"),
    ("SimTime.outputs:simulationTime", "PubOdom.inputs:timeStamp"),
    ("Odom.outputs:position", "PubOdom.inputs:position"), ("Odom.outputs:orientation", "PubOdom.inputs:orientation"),
    ("Odom.outputs:linearVelocity", "PubOdom.inputs:linearVelocity"),
    ("Odom.outputs:angularVelocity", "PubOdom.inputs:angularVelocity"),
    ("Odom.outputs:execOut", "PubOdomTF.inputs:execIn"), ("Context.outputs:context", "PubOdomTF.inputs:context"),
    ("SimTime.outputs:simulationTime", "PubOdomTF.inputs:timeStamp"),
    ("Odom.outputs:position", "PubOdomTF.inputs:translation"),
    ("Odom.outputs:orientation", "PubOdomTF.inputs:rotation"),
    ("Tick.outputs:tick", "PubJoints.inputs:execIn"), ("Context.outputs:context", "PubJoints.inputs:context"),
    ("SimTime.outputs:simulationTime", "PubJoints.inputs:timeStamp"),
    ("Tick.outputs:tick", "CamRP.inputs:execIn"),
    ("Tick.outputs:tick", "LidarRP.inputs:execIn"),
    ("LidarRP.outputs:execOut", "LidarPC.inputs:execIn"),
    ("LidarRP.outputs:renderProductPath", "LidarPC.inputs:renderProductPath"),
    ("Context.outputs:context", "LidarPC.inputs:context"),
]
if LEGGED:   # cmd_vel -> locomotion policy lives in the app (isaac/quadruped_controller.py)
    drop = ("CmdVel", "Lin", "Ang", "Diff")
    nodes = [n for n in nodes if n[0] not in drop]
    values = [v for v in values if v[0].split(".")[0] not in drop]
    conns = [c for c in conns if c[0].split(".")[0] not in drop and c[1].split(".")[0] not in drop]
    left = right = []
for n in ("CamRGB", "CamInfo"):
    conns += [("CamRP.outputs:execOut", f"{n}.inputs:execIn"),
              ("CamRP.outputs:renderProductPath", f"{n}.inputs:renderProductPath"),
              ("Context.outputs:context", f"{n}.inputs:context")]
for k in range(max(len(left), len(right))):            # one articulation controller per (left, right) pair
    jl, jr = left[min(k, len(left) - 1)], right[min(k, len(right) - 1)]
    nodes.append((f"Wheels{k}", "isaacsim.core.nodes.IsaacArticulationController"))
    values.append((f"Wheels{k}.inputs:jointNames", [jl.GetName(), jr.GetName()]))
    conns += [("Tick.outputs:tick", f"Wheels{k}.inputs:execIn"),
              ("Diff.outputs:velocityCommand", f"Wheels{k}.inputs:velocityCommand")]
og.Controller.edit({"graph_path": G, "evaluator_name": "execution"},
                   {K.CREATE_NODES: nodes, K.SET_VALUES: values, K.CONNECT: conns})


def rel(node: str, attr: str, targets: list[str]) -> None:
    st.GetPrimAtPath(f"{G}/{node}").GetRelationship(f"inputs:{attr}").SetTargets([Sdf.Path(t) for t in targets])


for k in range(max(len(left), len(right))):
    rel(f"Wheels{k}", "targetPrim", [str(art.GetPath())])
rel("Odom", "chassisPrim", [S])
rel("PubJoints", "targetPrim", [str(art.GetPath())])
rel("CamRP", "cameraPrim", [f"{S}/camera_link/camera_optical_frame/sensor"])
rel("LidarRP", "cameraPrim", [lidar_rp_prim])

root.SetCustomDataByKey("anytraverse:robot", {
    "name": NAME, "kind": spec["kind"], "policy": spec.get("policy", ""), "namespace": ns, "base_frame": BASE,
    "articulation": str(art.GetPath()), "wheel_radius": wr, "track": track, "max_speed": float(spec["max_speed"]),
})
st.GetRootLayer().Save()
log(f"saved {out.relative_to(REPO)}")

# robot.json: what the orchestrator / Nav2 config generator need without opening USD (all in the base frame)
import json  # noqa: E402

# robot box measured in step 4 *before* the sensors were added (lo/hi, base frame)
lmin = [min(lo[i], hi[i]) for i in range(3)]
lmax = [max(lo[i], hi[i]) for i in range(3)]
(OUT / "robot.json").write_text(json.dumps({
    "name": NAME, "kind": spec["kind"], "base_frame": BASE, "max_speed": float(spec["max_speed"]),
    "z_low": round(-float(spec["stand_height_m"]) if "stand_height_m" in spec else float(min(lmin[2], lmax[2])), 4),
    "footprint": [[round(float(x), 3), round(float(y), 3)] for x, y in
                  ((lmax[0], lmax[1]), (lmax[0], lmin[1]), (lmin[0], lmin[1]), (lmin[0], lmax[1]))],
    "wheel_radius": round(wr, 4), "track": round(track, 4),
    "camera": {"xyz": [round(v, 4) for v in cam_xyz], "pitch_deg": cam_cfg["pitch_deg"], "width": w_px,
               "height": h_px, "hfov_deg": cam_cfg["hfov_deg"]},
    "lidar": {"xyz": [round(v, 4) for v in lid_xyz], "config": f"{lid_cfg['config']}:{lid_cfg['variant']}"},
}, indent=2) + "\n")

# ------------------------------------------------------------------ 6. final URDF = base + sensor frames
if REMOTE and "urdf" not in spec:   # minimal description: the body as a box (Foxglove shows the robot; joints are not modelled)
    size = " ".join(f"{lmax[i] - lmin[i]:.3f}" for i in range(3))
    centre = " ".join(f"{(lmax[i] + lmin[i]) / 2:.3f}" for i in range(3))
    base_urdf.parent.mkdir(parents=True, exist_ok=True)
    base_urdf.write_text(f'''<?xml version="1.0"?>
<robot name="{NAME}">
  <link name="base_link">
    <visual><origin xyz="{centre}"/><geometry><box size="{size}"/></geometry>
      <material name="body"><color rgba="0.9 0.75 0.1 1"/></material></visual>
  </link>
</robot>
''')
tree = ET.parse(base_urdf)
r = tree.getroot()


def add_frame(name: str, parent: str, xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> None:
    ET.SubElement(r, "link", name=name)
    j = ET.SubElement(r, "joint", name=f"{name}_joint", type="fixed")
    ET.SubElement(j, "parent", link=parent)
    ET.SubElement(j, "child", link=name)
    ET.SubElement(j, "origin", xyz=" ".join(f"{v:.4f}" for v in xyz), rpy=" ".join(f"{v:.6f}" for v in rpy))


add_frame("camera_link", BASE, cam_xyz, (0.0, pitch, 0.0))
add_frame("camera_optical_frame", "camera_link", (0.0, 0.0, 0.0), (-math.pi / 2, 0.0, -math.pi / 2))
add_frame("lidar_link", BASE, lid_xyz, (0.0, 0.0, 0.0))
mast_link = ET.SubElement(r, "link", name="lidar_mast")    # visual only, for Foxglove
vis = ET.SubElement(mast_link, "visual")
ET.SubElement(ET.SubElement(vis, "geometry"), "cylinder", radius=f"{MAST_R}", length=f"{lid_cfg['mast_m']}")
ET.SubElement(ET.SubElement(vis, "material", name="mast"), "color", rgba="0.08 0.08 0.08 1")
cb_link = ET.SubElement(r, "link", name="camera_body")    # visual only, for Foxglove
vis = ET.SubElement(cb_link, "visual")
ET.SubElement(ET.SubElement(vis, "geometry"), "box", size=" ".join(f"{v}" for v in CAM_BOX_SIZE))
ET.SubElement(ET.SubElement(vis, "material", name="camera_body"), "color", rgba="0.15 0.15 0.17 1")
cj = ET.SubElement(r, "joint", name="camera_body_joint", type="fixed")
ET.SubElement(cj, "parent", link="camera_link")
ET.SubElement(cj, "child", link="camera_body")
ET.SubElement(cj, "origin", xyz=" ".join(f"{v:.4f}" for v in CAM_BOX_XYZ), rpy="0 0 0")
mj = ET.SubElement(r, "joint", name="lidar_mast_joint", type="fixed")
ET.SubElement(mj, "parent", link=BASE)
ET.SubElement(mj, "child", link="lidar_mast")
ET.SubElement(mj, "origin", xyz=" ".join(f"{v:.4f}" for v in mast_xyz), rpy="0 0 0")
ET.indent(r)
final = OUT / "urdf" / f"{NAME}.urdf"
final.write_text('<?xml version="1.0"?>\n' + ET.tostring(r, encoding="unicode") + "\n")
log(f"wrote {final.relative_to(REPO)}")
app.close()
