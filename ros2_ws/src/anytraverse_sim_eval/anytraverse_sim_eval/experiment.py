"""What every experiment shares: it runs in a session, records a bag and leaves a run record.

A new experiment is a subclass with a `name`, `title`, `description` and `run_trials()`, listed in cli.EXPERIMENTS (docs: "Add an experiment").
"""

from __future__ import annotations

import datetime as dt
import subprocess
import time
from pathlib import Path

from . import records
from .config import Cell, Params, run_name, slug
from .session import Processes, Session, foxglove_help, lock_file, log, logs_dir
from .world import World, repo_root


def git_sha(path: Path) -> str:
    r = subprocess.run(["git", "-C", str(path), "rev-parse", "--short", "HEAD"], capture_output=True, text=True)
    return r.stdout.strip() or "unknown"


class Experiment:
    """One run of an experiment by one evaluator.

    Attributes:
        name: Written into the run record and used with `pixi run eval -- --experiment NAME`.
        title, description: What the experiment manager shows; the description appears dim below the title.
        session: The loaded robot + world; `session.ros` and `session.sim` drive it.
        results: One dict per trial, saved as `laps` in the run record. Fill it as you go: an aborted run keeps it.
    """

    name = ""
    title = ""
    description = ""

    def __init__(self, params: Params, cell: Cell, user: str, bag_profile: str | None = None) -> None:
        self.p, self.cell, self.user = params, cell, user
        self.bag_profile = bag_profile or params.bag.get("profile", "lite")
        self.started = dt.datetime.now().astimezone()
        self.run_id = run_name(user, cell.world, cell.robot, self.started)
        self.bag_dir = repo_root() / "data" / "bags" / self.run_id
        self.log_dir = logs_dir() / self.run_id
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.procs = Processes(self.log_dir)
        self.session: Session | None = None
        self.results: list[dict] = []
        self.status, self.error = records.ABORTED, ""

    def run_trials(self) -> None:
        """The experiment itself: called with the session ready and the bag recording."""
        raise NotImplementedError

    def run(self, isaac_path: str | None) -> Path:
        """Run in the open session (`isaac_path` None) or in a new one; always cleans up and writes the record."""
        log(f"run {self.run_id}  (logs: {self.log_dir})")
        lock = None
        try:
            lock = lock_file("experiment.lock")
            if lock is None:
                raise RuntimeError("another experiment is already running")
            self.session = (Session.join(self.p, self.log_dir) if isaac_path is None else
                            Session.open(self.p, self.cell, isaac_path, self.log_dir, owner="eval"))
            print(foxglove_help(self.cell.robot))
            input("Press Enter to start recording and run the experiment ... ")
            self._start_bag()
            self.session.ros.clear_costmaps()
            self.run_trials()
            self.status = records.COMPLETED
            self.session.ros.event("run_end", status=self.status)
            time.sleep(1.0)
        except KeyboardInterrupt:
            self.error = "interrupted by the evaluator (Ctrl+C)"
            log("interrupted: stopping ...")
        except Exception as e:  # noqa: BLE001 - any failure must still clean up and be recorded
            self.error = f"{type(e).__name__}: {e}"
            log(f"\033[31mERROR\033[0m {self.error} (see {self.log_dir})")
        finally:
            self.procs.stop()
            if self.session is not None:
                self.session.close()
            if lock is not None:
                lock.close()
        path = records.write_run(self._metadata())
        log(f"metadata -> {path.relative_to(repo_root())}; bag -> data/bags/{self.run_id}")
        return path

    def _start_bag(self) -> None:
        self.bag_dir.parent.mkdir(parents=True, exist_ok=True)
        self.procs.start("rosbag", [
            "ros2", "bag", "record", "-o", str(self.bag_dir), "--storage", "mcap",
            "--storage-preset-profile", "zstd_fast", "--use-sim-time",
            "--custom-data", f"evaluator={self.user}", f"robot={self.cell.robot}", f"world={self.cell.world}",
            "--topics", *self.p.bag_topics(self.cell.robot, self.bag_profile)])
        log(f"recording ({self.bag_profile}, evaluator {self.user}) -> {self.bag_dir}")

    def _metadata(self) -> dict:
        root = repo_root()
        containers = root / "external" / "anytraverse-ros-containerized"
        world = World(self.cell.world)
        size = sum(f.stat().st_size for f in self.bag_dir.glob("*")) if self.bag_dir.exists() else 0
        return {
            "run_id": self.run_id, "experiment": self.name,
            "user": {"name": self.user, "slug": slug(self.user)},
            "robot": self.cell.robot, "world": self.cell.world,
            "start": {"name": self.cell.start, **vars(world.point(self.cell.start))}, "goal": {"name": self.cell.goal, **vars(world.point(self.cell.goal))},
            "init_prompt": self.cell.init_prompt,
            "status": self.status, "error": self.error,
            "started_at": self.started.isoformat(timespec="seconds"),
            "finished_at": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
            "protocol": self.p.protocol, "sim": self.p.sim,
            "laps": self.results,
            "bag": {"dir": f"data/bags/{self.run_id}", "profile": self.bag_profile, "size_mb": round(size / 1e6, 1)},
            "versions": {
                "isaaclab_experiments": git_sha(root),
                "anytraverse-ros-containerized": git_sha(containers),
                "anytraverse_ros": git_sha(containers / "src" / "perception" / "anytraverse_ros"),
                "semantic_segmentation_layer": git_sha(containers / "src" / "navigation" / "semantic_segmentation_layer"),
            },
        }
