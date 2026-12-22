"""The AnyTraverse extension: AnyTraverse, Nav2 and the Foxglove bridge on top of a session (robot + world).

`pixi run sim` opens a session with it. `pixi run eval` adds it to a bare `pixi run spawn` canvas for one experiment
and takes it down afterwards, so the canvas is bare again.
"""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

from .config import Cell, Params
from .processes import Processes, log
from .ros_node import RosNode
from .world import Robot, repo_root

ANYTRAVERSE_CONTAINER = "anytraverse-sim-perception"


def config_dir(robot: str) -> Path:
    """Nav2 + AnyTraverse configs and Foxglove layout of a robot."""
    return repo_root() / "external" / "anytraverse-ros-containerized" / "config" / "sim" / robot


class AnyTraverseStack:
    """AnyTraverse + Nav2 + Foxglove bridge (docker compose) and their host helpers (anytraverse_support.launch.py).

    Args:
        cell: Robot, world and starting prompt.
        params: Experiment parameters (bag image rate).
        log_dir: Where its logs go.
    """

    def __init__(self, cell: Cell, params: Params, log_dir: Path) -> None:
        self.cell, self.params = cell, params
        self.procs = Processes(log_dir)

    def start(self) -> None:
        """Start the containers and helpers; needs no simulation yet, so it can load in parallel with Isaac."""
        robot = self.cell.robot
        log("starting AnyTraverse, Nav2 and the Foxglove bridge (docker compose)")
        self.procs.compose_up(dict(os.environ, CONFIG_DIR=str(config_dir(robot)), INIT_PROMPT=self.cell.init_prompt,
                                   ROBOTS_DIR=str(repo_root() / "assets" / "robots")))
        self.procs.start("anytraverse_support", [
            "ros2", "launch", "anytraverse_sim_eval", "anytraverse_support.launch.py", f"robot:={robot}",
            f"bag_image_hz:={float(self.params.bag.get('image_hz', 2))}"])

    @staticmethod
    def wait_ready(ros: RosNode) -> None:
        """Block until Nav2 takes goals and AnyTraverse publishes traversability maps."""
        log("waiting for Nav2 and AnyTraverse (first run downloads the model weights) ...")
        ros.wait("Nav2 navigate_to_pose", lambda: ros.nav.wait_for_server(timeout_sec=1.0), 300)
        ros.wait("AnyTraverse /trav_map", lambda: ros.trav_maps > 0, 1800)

    @staticmethod
    def restart_anytraverse(ros: RosNode) -> None:
        """Restart AnyTraverse so that it starts without memory of earlier runs (its history would hide calls)."""
        log("restarting AnyTraverse, so it forgets earlier runs ...")
        subprocess.run(["docker", "restart", ANYTRAVERSE_CONTAINER], check=True, stdout=subprocess.DEVNULL)
        ros.trav_maps = 0

    def stop(self) -> None:
        """Take the stack down; the session (robot + world) keeps running. Safe to call twice."""
        self.procs.stop()


def check_stack_ready(robot: Robot) -> list[str]:
    """Things the stack needs, as human-readable problems."""
    cfg = config_dir(robot.name)
    if not (cfg / "nav2_params.yaml").exists():
        return [f"no Nav2/AnyTraverse config for {robot.name} ({cfg}); run `pixi run gen-configs`"]
    return []
