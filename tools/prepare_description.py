"""Step 1 of a robot build (pixi `robots` env): source description -> self-contained base URDF in the repo.

    pixi run -e robots python tools/prepare_description.py <robot> [--src-root DIR]

For a robot in tools/robots/specs.yaml with a `xacro` or `urdf` source this:
  * expands the xacro (or reads the URDF; a `urdf.file` ending in .xacro is expanded too),
  * drops simulator-specific blocks (<gazebo>, <ros2_control>, <transmission>),
  * copies every referenced mesh into  assets/robots/share/anytraverse_sim_robots/<robot>/meshes/<pkg>/...
  * rewrites mesh URIs to  package://anytraverse_sim_robots/<robot>/meshes/<pkg>/...
and writes  .../<robot>/urdf/<robot>_base.urdf  (sensors are appended later by tools/build_robot_usd.py).

`assets/robots` is laid out as an ament prefix, so robot_state_publisher, foxglove_bridge and the Isaac URDF
importer all resolve those package:// URIs once it is on AMENT_PREFIX_PATH (or passed as ros_package_paths).
"""

from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
PREFIX = REPO / "assets" / "robots"
PKG = "anytraverse_sim_robots"
DROP_TAGS = ("gazebo", "ros2_control", "transmission")


def load_spec(robot: str) -> dict:
    """Return the spec of ``robot`` from tools/robots/specs.yaml."""
    specs = yaml.safe_load((REPO / "tools" / "robots" / "specs.yaml").read_text())
    if robot not in specs["robots"]:
        raise SystemExit(f"unknown robot {robot!r}; known: {sorted(specs['robots'])}")
    return specs["robots"][robot]


def expand_xacro(robot: str, src: dict) -> str:
    """Expand a Clearpath-style platform macro into URDF text."""
    pkg = src["package"]
    includes = "\n".join(f'  <xacro:include filename="$(find {pkg})/{inc}"/>' for inc in src["includes"])
    doc = (f'<?xml version="1.0"?>\n<robot name="{robot}" xmlns:xacro="http://www.ros.org/wiki/xacro">\n'
           f"{includes}\n  <xacro:{src['macro']}/>\n</robot>\n")
    with tempfile.NamedTemporaryFile("w", suffix=".xacro") as f:
        f.write(doc)
        f.flush()
        return subprocess.run(["xacro", f.name], check=True, capture_output=True, text=True).stdout


def expand_xacro_file(path: Path, src: dict, src_root: Path) -> str:
    """Expand a vendor xacro file whose package isn't installed: a temporary ament prefix makes $(find) work."""
    import os

    with tempfile.TemporaryDirectory() as prefix:
        share = Path(prefix) / "share"
        share.mkdir()
        (share / src["package"]).symlink_to((src_root / src["package_dir"]).resolve())
        marker = share / "ament_index" / "resource_index" / "packages" / src["package"]
        marker.parent.mkdir(parents=True)
        marker.touch()
        env = dict(os.environ, AMENT_PREFIX_PATH=f"{prefix}:{os.environ.get('AMENT_PREFIX_PATH', '')}")
        return subprocess.run(["xacro", str(path)], check=True, capture_output=True, text=True, env=env).stdout


def package_dir(pkg: str, src: dict, src_root: Path | None) -> Path:
    """Locate a ROS package's share dir: explicit `package_dir` under --src-root, else the ament index."""
    if src.get("package") == pkg and "package_dir" in src:
        if src_root is None:
            raise SystemExit("this robot's description is not installed: pass --src-root (see specs.yaml `source`)")
        return src_root / src["package_dir"]
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory(pkg))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("robot")
    ap.add_argument("--src-root", type=Path, help="checkout dir for descriptions not installed via pixi")
    args = ap.parse_args()
    spec = load_spec(args.robot)

    if "xacro" in spec:
        src = spec["xacro"]
        text = expand_xacro(args.robot, src)
    elif "urdf" in spec:
        src = spec["urdf"]
        if args.src_root is None:
            raise SystemExit("--src-root is required for a `urdf` source")
        text = (args.src_root / src["file"]).read_text()
        if src["file"].endswith(".xacro"):
            text = expand_xacro_file(args.src_root / src["file"], src, args.src_root)
    else:
        raise SystemExit(f"{args.robot}: no xacro/urdf source (USD robots skip this step)")

    root = ET.fromstring(text)
    root.set("name", args.robot)
    if "root_link" in spec:                  # every robot's body frame is called base_link
        for el in root.iter():
            for k in ("name", "link"):
                if el.tag in ("link", "parent", "child") and el.get(k) == spec["root_link"]:
                    el.set(k, "base_link")
    for tag in DROP_TAGS:
        for el in root.findall(tag):
            root.remove(el)

    out_dir = PREFIX / "share" / PKG / args.robot
    mesh_dir = out_dir / "meshes"
    if mesh_dir.exists():
        shutil.rmtree(mesh_dir)
    n = 0
    for mesh in root.iter("mesh"):
        uri = mesh.get("filename", "")
        if uri.startswith("../"):            # relative to the URDF file: <package dir>/urdf/x.urdf -> ../meshes/y
            uri = f"package://{src['package']}/{uri[3:]}"
        m = re.match(r"package://([^/]+)/(.+)", uri)
        if not m:
            raise SystemExit(f"unsupported mesh URI {mesh.get('filename')!r}")
        pkg, rel = m.groups()
        dst = mesh_dir / pkg / rel
        if not dst.exists():
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(package_dir(pkg, src, args.src_root) / rel, dst)
            n += 1
        mesh.set("filename", f"package://{PKG}/{args.robot}/meshes/{pkg}/{rel}")

    ET.indent(root)
    (out_dir / "urdf").mkdir(parents=True, exist_ok=True)
    out = out_dir / "urdf" / f"{args.robot}_base.urdf"
    out.write_text('<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n")
    # ament prefix marker so package:// resolves through the ament index
    marker = PREFIX / "share" / "ament_index" / "resource_index" / "packages" / PKG
    marker.parent.mkdir(parents=True, exist_ok=True)
    marker.touch()
    print(f"[prepare] {args.robot}: {n} meshes vendored, wrote {out.relative_to(REPO)}")


if __name__ == "__main__":
    main()
