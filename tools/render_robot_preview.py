"""Render a preview image of each built robot (materials check + docs pictures).

    pixi run tools/run_isaac.sh tools/render_robot_preview.py [robot ...]   # default: all
Writes docs/assets/robots/<robot>.jpg (lit grey ground, 3/4 front view, 600 px wide).
"""

from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
PKG_DIR = REPO / "assets" / "robots" / "share" / "anytraverse_sim_robots"
OUT = REPO / "docs" / "assets" / "robots"
robots = sys.argv[1:] or sorted(p.parent.name for p in PKG_DIR.glob("*/robot.json"))

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "width": 800, "height": 600})

import json  # noqa: E402

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, UsdGeom, UsdLux  # noqa: E402

OUT.mkdir(parents=True, exist_ok=True)
for name in robots:
    meta = json.loads((PKG_DIR / name / "robot.json").read_text())
    omni.usd.get_context().new_stage()
    st = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdLux.DomeLight.Define(st, "/World/Dome").CreateIntensityAttr(900.0)
    sun = UsdLux.DistantLight.Define(st, "/World/Sun")
    sun.CreateIntensityAttr(2500.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-40, 0, 30))
    ground = UsdGeom.Mesh.Define(st, "/World/Ground")
    ground.CreatePointsAttr([(-20, -20, 0), (20, -20, 0), (20, 20, 0), (-20, 20, 0)])
    ground.CreateFaceVertexCountsAttr([4])
    ground.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    ground.CreateDisplayColorAttr([(0.55, 0.55, 0.52)])
    holder = UsdGeom.Xform.Define(st, "/World/Holder")
    holder.AddTranslateOp().Set(Gf.Vec3d(0, 0, -float(meta["z_low"])))
    robot = st.DefinePrim(f"/World/Holder/{name}", "Xform")
    robot.GetReferences().AddReference(str(PKG_DIR / name / "usd" / f"{name}_eval.usda"))
    size = max(abs(v) for xy in meta["footprint"] for v in xy) * 2
    d = 1.6 * size + 0.8
    for _ in range(30):
        app.update()
    cam = rep.create.camera(position=(d, -0.8 * d, 0.6 * d), look_at=(0, 0, 0.4 * size))
    rp = rep.create.render_product(cam, (800, 600))
    ann = rep.AnnotatorRegistry.get_annotator("rgb")
    ann.attach(rp)
    for _ in range(60):          # textures stream in / RTX converges
        app.update()
    rep.orchestrator.step()
    img = np.asarray(ann.get_data())[..., :3]
    im = Image.fromarray(img)
    im.thumbnail((600, 600))
    im.save(OUT / f"{name}.jpg", quality=85)
    print(f"[preview] {name} -> {OUT / f'{name}.jpg'}", flush=True)
    ann.detach()
    rp.destroy()
app.close()
