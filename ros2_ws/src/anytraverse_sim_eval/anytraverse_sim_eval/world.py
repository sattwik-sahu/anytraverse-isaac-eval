"""Repository paths, worlds (spawn/goal points, terrain height) and robot metadata. Pure python, no ROS."""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

import numpy as np
import yaml


def repo_root() -> Path:
    """Root of the evaluation repo (pixi sets PIXI_PROJECT_ROOT; else walk up from this file)."""
    env = os.environ.get("PIXI_PROJECT_ROOT")
    if env:
        return Path(env)
    for p in Path(__file__).resolve().parents:
        if (p / "params" / "experiment.yaml").exists():
            return p
    raise RuntimeError("cannot find the repo root (run through `pixi run`)")


ROBOTS_PKG = "anytraverse_sim_robots"


@dataclass(frozen=True)
class Pose2D:
    """A world-frame position with heading. z is the terrain height there (not the robot height)."""

    x: float
    y: float
    z: float
    yaw: float  # rad, counter-clockwise from +x


@dataclass(frozen=True)
class Robot:
    """A robot built by tools/build_robot_usd.py (reads its robot.json)."""

    name: str

    @property
    def dir(self) -> Path:
        return repo_root() / "assets" / "robots" / "share" / ROBOTS_PKG / self.name

    @cached_property
    def meta(self) -> dict:
        return json.loads((self.dir / "robot.json").read_text())

    @property
    def usd(self) -> Path:
        return self.dir / "usd" / f"{self.name}_eval.usda"

    @property
    def urdf(self) -> Path:
        return self.dir / "urdf" / f"{self.name}.urdf"


@dataclass(frozen=True)
class World:
    """A pre-built offroad world in assets/worlds/<name>/ (usdz + nav/ data from offroad-isaac-worlds)."""

    name: str

    @property
    def dir(self) -> Path:
        return repo_root() / "assets" / "worlds" / self.name

    @property
    def usdz(self) -> Path:
        return self.dir / f"{self.name}.usdz"

    def is_fetched(self) -> bool:
        """False while the usdz is still a Git LFS pointer (see `pixi run fetch-worlds`)."""
        return self.usdz.exists() and self.usdz.stat().st_size > 1024

    @cached_property
    def experiments(self) -> dict:
        return yaml.safe_load((self.dir / "nav" / "experiments.yaml").read_text())

    @cached_property
    def _height(self) -> tuple[np.ndarray, float, float]:
        hm = np.load(self.dir / "nav" / "heightmap.npy")
        meta = json.loads((self.dir / "nav" / "metadata.json").read_text())
        half = float(meta.get("half_size_m", meta.get("size_m", (hm.shape[0] - 1) * 0.25) / 2))
        return hm, half, 2 * half / (hm.shape[0] - 1)

    def ground(self, x: float, y: float) -> float:
        """Terrain height at (x, y): bilinear on the terrain mesh grid (same as offroad-isaac-worlds spawn_sim)."""
        hm, half, res = self._height
        fx, fy = (x + half) / res, (y + half) / res
        i = int(np.clip(math.floor(fx), 0, hm.shape[1] - 2))
        j = int(np.clip(math.floor(fy), 0, hm.shape[0] - 2))
        ax, ay = fx - i, fy - j
        return float((hm[j, i] * (1 - ax) + hm[j, i + 1] * ax) * (1 - ay)
                     + (hm[j + 1, i] * (1 - ax) + hm[j + 1, i + 1] * ax) * ay)

    def point(self, name: str) -> Pose2D:
        """Spawn (sN, with heading) or goal (gN) point from nav/experiments.yaml."""
        p = self.experiments["points"][name]
        return Pose2D(float(p["x"]), float(p["y"]), float(p["z"]), math.radians(float(p.get("yaw_deg", 0.0))))

    def spawn_height(self, start: Pose2D, robot: Robot, clearance: float = 0.05) -> float:
        """Robot frame z so its lowest point clears the highest ground under its (rotated) footprint."""
        c, s = math.cos(start.yaw), math.sin(start.yaw)
        pts = [(0.0, 0.0)] + [tuple(v) for v in robot.meta["footprint"]]
        g = max(self.ground(start.x + c * px - s * py, start.y + s * px + c * py) for px, py in pts)
        return g - float(robot.meta["z_low"]) + clearance


def yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    """(x, y, z, w) quaternion for a rotation of yaw about +z."""
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)
