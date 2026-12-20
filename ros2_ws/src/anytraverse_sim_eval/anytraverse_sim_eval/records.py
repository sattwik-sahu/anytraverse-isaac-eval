"""Per-run metadata (data/runs/<run>.json, committed) and the index of all runs (data/index.json).

Bags themselves stay local in data/bags/<run>/ (gitignored); the maintainer collects them from each evaluator.
"""

from __future__ import annotations

import json
from pathlib import Path

from .world import repo_root

COMPLETED = "completed"  # every lap was run (each lap may still have failed: that is a result, not an error)
DEFAULT_EXPERIMENT = "populate_history"  # records written before there were several experiments
ABORTED = "aborted"      # stopped early (Ctrl+C, crash); does not complete the grid cell


def runs_dir() -> Path:
    return repo_root() / "data" / "runs"


def write_run(meta: dict, directory: Path | None = None) -> Path:
    """Write one run's metadata and refresh data/index.json. Returns the run file."""
    directory = directory or runs_dir()
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"{meta['run_id']}.json"
    path.write_text(json.dumps(meta, indent=2) + "\n")
    write_index(directory)
    return path


def load_runs(directory: Path | None = None) -> list[dict]:
    directory = directory or runs_dir()
    return [json.loads(p.read_text()) for p in sorted(directory.glob("*.json"))]


def write_index(directory: Path | None = None) -> Path:
    """data/index.json: one summary line per run plus the list of evaluators (regenerated, never edited)."""
    directory = directory or runs_dir()
    runs = load_runs(directory)
    index = {
        "users": sorted({r["user"]["slug"] for r in runs}),
        "runs": [{
            "run_id": r["run_id"], "user": r["user"]["slug"], "robot": r["robot"], "world": r["world"],
            "experiment": r.get("experiment", DEFAULT_EXPERIMENT),
            "status": r["status"], "laps": [lap["result"] for lap in r.get("laps", [])],
            "hoc_requests": [lap.get("hoc_requests", 0) for lap in r.get("laps", [])],
        } for r in runs],
    }
    path = directory.parent / "index.json"
    path.write_text(json.dumps(index, indent=2) + "\n")
    return path


def completed_cells(user_slug: str, experiment: str = DEFAULT_EXPERIMENT, directory: Path | None = None) -> set[tuple[str, str]]:
    """(robot, world) pairs this evaluator has completed in this experiment: drives the green boxes of the TUI grid."""
    return {(r["robot"], r["world"]) for r in load_runs(directory)
            if r.get("experiment", DEFAULT_EXPERIMENT) == experiment and r["user"]["slug"] == user_slug and r["status"] == COMPLETED}
