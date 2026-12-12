"""Turn an Isaac Lab 3.0 training run into the files Isaac Sim 6.2's RobotPolicyRunner deploys.

    python3 training/go2_rough/make_deploy_files.py training/go2_rough/logs/rsl_rl/go2_offroad_blind/<run>

Needs `train.sh play --checkpoint ...` to have exported <run>/exported/policy.pt first. Writes
assets/policies/go2_offroad/{policy.pt, env.yaml, IO_descriptors.yaml} and pins the policy's sha256 in
isaac/quadruped_controller.py.

Why env.yaml is not copied as is: Isaac Lab 3.0 exports a newer env schema (namespaced USD props, `*_sim` and
`actuator_*` limits) than Isaac Sim 6.2's runner reads. So env.yaml starts from the bundled Go2 deployment config
(the schema the runner was written for, same robot / gains / timing) with the actuator limits our policy was trained
with patched in. Every other deployment-relevant value is checked to be equal, else this script stops.
"""

from __future__ import annotations

import hashlib
import re
import shutil
import sys
import urllib.request
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
OUT = REPO / "assets" / "policies" / "go2_offroad"
BUNDLED_ENV = ("https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.2/Isaac/Samples/"
               "Policies/go2/physx_env.yaml")


class _Loader(yaml.SafeLoader):
    pass


_Loader.add_constructor("tag:yaml.org,2002:python/tuple", lambda ld, n: tuple(ld.construct_sequence(n)))
_Loader.add_multi_constructor("", lambda ld, s, n: None)


def _load(text: str) -> dict:
    return yaml.load(text, Loader=_Loader)


def main(run: Path) -> None:
    exported = run / "exported" / "policy.pt"
    if not exported.is_file():
        raise SystemExit(f"{exported} missing: run `train.sh play --checkpoint ...` first")
    ours_text = (run / "params" / "env.yaml").read_text()
    bundled_text = urllib.request.urlopen(BUNDLED_ENV, timeout=60).read().decode()
    ours, bundled = _load(ours_text), _load(bundled_text)

    # values the runner uses that must already agree
    ro, rb = ours["scene"]["robot"], bundled["scene"]["robot"]
    checks = {
        "decimation": (ours["decimation"], bundled["decimation"]),
        "sim.dt": (ours["sim"]["dt"], bundled["sim"]["dt"]),
        "init joint_pos": (ro["init_state"]["joint_pos"], rb["init_state"]["joint_pos"]),
        "action scale": (ours["actions"]["joint_pos"]["scale"], bundled["actions"]["joint_pos"]["scale"]),
        "stiffness": (ro["actuators"]["base_legs"]["stiffness"], rb["actuators"]["base_legs"]["stiffness"]),
        "damping": (ro["actuators"]["base_legs"]["damping"], rb["actuators"]["base_legs"]["damping"]),
        "actuator class": (ro["actuators"]["base_legs"]["class_type"], rb["actuators"]["base_legs"]["class_type"]),
    }
    bad = {k: v for k, v in checks.items() if v[0] != v[1]}
    if bad:
        raise SystemExit(f"training and bundled deployment config differ, patch them too: {bad}")

    # actuator limits: Isaac Lab 3.0 keeps them in actuator_effort_limit / actuator_velocity_limit
    act = ro["actuators"]["base_legs"]
    eff = act.get("effort_limit") or act["actuator_effort_limit"]
    vel = act.get("velocity_limit") or act["actuator_velocity_limit"]
    sat = act.get("saturation_effort") or eff

    def block(name: str, value) -> str:
        if isinstance(value, dict):
            return f"        {name}:\n" + "".join(f"          {k!r}: {float(v)}\n" for k, v in value.items())
        return f"        {name}: {float(value)}\n"

    new_text, n = re.subn(
        r"        effort_limit: [^\n]*\n        velocity_limit: [^\n]*\n",
        block("effort_limit", eff) + block("velocity_limit", vel), bundled_text, count=1)
    new_text, m = re.subn(r"        saturation_effort: [^\n]*\n", block("saturation_effort", sat), new_text, count=1)
    if (n, m) != (1, 1):
        raise SystemExit("bundled env.yaml layout changed; update the patch patterns")
    header = (f"# Deployment config for assets/policies/go2_offroad/policy.pt, made by training/go2_rough/"
              f"make_deploy_files.py:\n# NVIDIA's bundled Go2 physx_env.yaml ({BUNDLED_ENV}) with the actuator limits "
              f"used in training ({run.name}).\n")
    patched = _load(new_text)["scene"]["robot"]["actuators"]["base_legs"]
    assert patched["effort_limit"] == eff and patched["velocity_limit"] == vel, patched

    OUT.mkdir(parents=True, exist_ok=True)
    shutil.copy2(exported, OUT / "policy.pt")
    shutil.copy2(run / "io_descriptors" / "IO_descriptors.yaml", OUT / "IO_descriptors.yaml")
    (OUT / "env.yaml").write_text(header + new_text)
    sha = hashlib.sha256((OUT / "policy.pt").read_bytes()).hexdigest()
    ctrl = REPO / "isaac" / "quadruped_controller.py"
    src, k = re.subn(r'^GO2_OFFROAD_SHA256 = "[^"]*"', f'GO2_OFFROAD_SHA256 = "{sha}"', ctrl.read_text(), flags=re.M)
    if k != 1:
        raise SystemExit("GO2_OFFROAD_SHA256 not found in isaac/quadruped_controller.py")
    ctrl.write_text(src)
    print(f"wrote {OUT}/{{policy.pt, env.yaml, IO_descriptors.yaml}}; sha256 {sha} pinned in {ctrl.relative_to(REPO)}")
    print(f"actuator limits: effort {eff}, velocity {vel}, saturation {sat}")


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve())
