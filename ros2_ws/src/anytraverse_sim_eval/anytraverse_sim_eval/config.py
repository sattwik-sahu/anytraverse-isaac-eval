"""Experiment parameters (params/experiment.yaml), the evaluator's .env, and run naming. Pure python, no ROS."""

from __future__ import annotations

import datetime as dt
import re
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from .world import repo_root


@dataclass(frozen=True)
class Cell:
    """One experiment of the grid: a robot in a world, from spawn point `start` to goal point `goal`."""

    robot: str
    world: str
    start: str
    goal: str
    init_prompt: str


@dataclass
class Params:
    """params/experiment.yaml."""

    robots: list[str]
    worlds: dict[str, dict]
    init_prompt: str
    protocol: dict
    sim: dict
    bag: dict
    raw: dict = field(repr=False, default_factory=dict)

    @classmethod
    def load(cls, path: Path | None = None) -> "Params":
        path = path or repo_root() / "params" / "experiment.yaml"
        d = yaml.safe_load(path.read_text())
        return cls(robots=list(d["robots"]), worlds=dict(d["worlds"]), init_prompt=str(d["init_prompt"]),
                   protocol=dict(d["protocol"]), sim=dict(d["sim"]), bag=dict(d["bag"]), raw=d)

    def cell(self, robot: str, world: str) -> Cell:
        """The experiment for (robot, world); a world's own init_prompt overrides the global one."""
        w = self.worlds[world] or {}
        start, goal = w.get("pair", ["s1", "g1"])
        return Cell(robot, world, start, goal, str(w.get("init_prompt", self.init_prompt)))

    def bag_topics(self, robot: str, profile: str | None = None) -> list[str]:
        """Topics to record for ``robot``.

        Args:
            robot: Robot name, fills ``{robot}`` in the topic list.
            profile: ``lite`` (``bag.topics``) or ``full`` (plus ``bag.full_topics``). None: ``bag.profile``.
        """
        profile = profile or self.bag.get("profile", "lite")
        if profile not in ("lite", "full"):
            raise ValueError(f"bag profile must be lite or full, got {profile!r}")
        topics = list(self.bag["topics"]) + (list(self.bag.get("full_topics", [])) if profile == "full" else [])
        return [t.format(robot=robot) for t in topics]


# ------------------------------------------------------------------ .env (evaluator identity, local paths)
def env_path() -> Path:
    return repo_root() / ".env"


def read_env(path: Path | None = None) -> dict[str, str]:
    """KEY=VALUE lines of .env (missing file -> {})."""
    path = path or env_path()
    out: dict[str, str] = {}
    if path.exists():
        for line in path.read_text().splitlines():
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, v = line.split("=", 1)
                out[k.strip()] = v.strip().strip('"').strip("'")
    return out


def write_env(values: dict[str, str], path: Path | None = None) -> None:
    """Set keys in .env, keeping the other lines."""
    path = path or env_path()
    lines = path.read_text().splitlines() if path.exists() else ["# local, gitignored: written by `pixi run eval`"]
    keys = set(values)
    lines = [ln for ln in lines if ln.split("=", 1)[0].strip() not in keys]
    lines += [f'{k}="{v}"' for k, v in values.items()]
    path.write_text("\n".join(lines) + "\n")


def slug(name: str) -> str:
    """File-name-safe form of an evaluator name: 'Jane Doe' -> 'jane-doe'."""
    s = re.sub(r"[^a-z0-9]+", "-", name.strip().lower()).strip("-")
    if not s:
        raise ValueError(f"name {name!r} has no usable characters")
    return s


def run_name(user: str, world: str, robot: str, when: dt.datetime | None = None) -> str:
    """Bag / run id: <user>__<world>__<robot>__<YYYYmmdd-HHMMSS> (local time)."""
    when = when or dt.datetime.now()
    return f"{slug(user)}__{world}__{robot}__{when.strftime('%Y%m%d-%H%M%S')}"
