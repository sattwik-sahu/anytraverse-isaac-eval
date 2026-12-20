"""The two commands (after a one-time `pixi run build`; neither builds anything):

pixi run sim    load a robot and a world and keep them open, with AnyTraverse, Nav2 and Foxglove
pixi run eval   run an experiment: in the open sim if there is one, else in its own (which closes afterwards)

`eval` opens the experiment manager (tui.py): your name (first time only, kept in the gitignored .env; it goes into the
bag name, its metadata and the run record), the experiment, the robot and the world. Flags skip these questions.
"""

from __future__ import annotations

import argparse
import datetime as dt
import os
import time
from pathlib import Path

from . import records
from .config import Cell, Params, read_env, slug, write_env
from .experiment import Experiment
from .populate_history import PopulateHistory
from .session import Session, check_ready, docker_images_missing, foxglove_help, log, logs_dir
from .tui import Choice, Manager

EXPERIMENTS: dict[str, type[Experiment]] = {e.name: e for e in (PopulateHistory,)}


def isaac_path() -> str:
    """Isaac Sim folder: asked once, kept in .env."""
    saved = read_env().get("ISAACSIM_PATH")
    path = saved or os.environ.get("isaac_sim_package_path", str(Path.home() / "isaacsim"))
    while not (Path(path) / "python.sh").exists():
        path = input(f"Isaac Sim 6.2 not found at {path}. Path to your Isaac Sim folder: ").strip()
    if path != saved:
        write_env({"ISAACSIM_PATH": path})
    return path


def check_images() -> None:
    missing = docker_images_missing()
    if missing:
        raise SystemExit(f"docker images not built: {missing}. Run `pixi run build` once, then try again.")


def check_args(params: Params, robot: str | None, world: str | None) -> None:
    for kind, name, known in (("robot", robot, params.robots), ("world", world, list(params.worlds))):
        if name is not None and name not in known:
            raise SystemExit(f"unknown {kind} {name!r}. Choose one of: {', '.join(known)}")
    if (robot is None) != (world is None):
        raise SystemExit("give both --robot and --world, or neither (then you choose in the grid)")


def is_ready(cell: Cell) -> bool:
    """Prints what is missing for this cell, if anything."""
    problems = check_ready(cell)
    for p in problems:
        log(f"\033[31mcannot run:\033[0m {p}")
    return not problems


def sim_main() -> None:
    """`pixi run sim`."""
    ap = argparse.ArgumentParser(prog="pixi run sim", description="Load a robot and a world and keep them open.")
    ap.add_argument("--robot")
    ap.add_argument("--world")
    a = ap.parse_args()
    params, isaac = Params.load(), isaac_path()
    check_args(params, a.robot, a.world)
    check_images()
    if Session.running() is not None:
        raise SystemExit("a simulation is already running: stop it first (Ctrl+C in its terminal)")
    choice = Choice("", "", a.robot, a.world) if a.robot else Manager(params.robots, list(params.worlds)).run()
    if choice is None:
        return
    cell = params.cell(choice.robot, choice.world)
    if not is_ready(cell):
        raise SystemExit(1)
    log_dir = logs_dir() / f"sim__{cell.world}__{cell.robot}__{dt.datetime.now():%Y%m%d-%H%M%S}"
    log(f"logs: {log_dir}")
    session = None
    try:
        session = Session.open(params, cell, isaac, log_dir, owner="sim")
        session.disconnect()
        print(foxglove_help(cell.robot))
        log(f"\033[1;32mready\033[0m: {cell.robot} in {cell.world}. Run `pixi run eval` in another terminal. Ctrl+C here stops it.")
        while session.alive():
            time.sleep(1.0)
        log(f"\033[31mIsaac Sim stopped\033[0m (see {log_dir})")
    except KeyboardInterrupt:
        pass
    except Exception as e:  # noqa: BLE001
        raise SystemExit(f"{type(e).__name__}: {e} (see {log_dir})") from None
    finally:
        if session is not None:
            log("stopping the simulation ...")
            session.close()


def eval_main() -> None:
    """`pixi run eval`."""
    ap = argparse.ArgumentParser(prog="pixi run eval", description="Run an experiment.")
    ap.add_argument("--user", help="evaluator name (default: the saved one; asked the first time)")
    ap.add_argument("--experiment", choices=list(EXPERIMENTS))
    ap.add_argument("--robot")
    ap.add_argument("--world")
    ap.add_argument("--bag", choices=["lite", "full"], help="bag profile for this session (default: bag.profile in params)")
    a = ap.parse_args()
    params = Params.load()
    check_args(params, a.robot, a.world)
    running, cell = Session.running(), (a.robot, a.world) if a.robot else None
    if running is not None:
        if running["owner"] != "sim":
            raise SystemExit("another `pixi run eval` is running: wait for it or stop it first")
        open_cell = Cell(**running["cell"])
        if cell not in (None, (open_cell.robot, open_cell.world)):
            raise SystemExit(f"the running simulation has {open_cell.robot} in {open_cell.world}. Stop it (Ctrl+C in its "
                             "terminal) to use another robot or world.")
        cell = (open_cell.robot, open_cell.world)
    else:
        isaac = isaac_path()
        check_images()
    while True:
        saved = read_env().get("EVALUATOR_NAME", "")
        user = a.user or saved
        if user and cell and (a.experiment or a.robot):             # nothing left to ask
            choice = Choice(user, a.experiment or PopulateHistory.name, *cell)
        else:
            choice = Manager(params.robots, list(params.worlds), user,
                             {e.name: (e.title, e.description) for e in EXPERIMENTS.values()},
                             lambda name, experiment: records.completed_cells(slug(name), experiment),
                             a.experiment or "", cell).run()
            if choice is None:
                return
        if choice.user not in (saved, a.user):
            write_env({"EVALUATOR_NAME": choice.user})
        experiment = EXPERIMENTS[choice.experiment]
        if running is not None:
            log(f"{experiment.title}: using the running simulation ({open_cell.robot} in {open_cell.world})")
            experiment(params, open_cell, choice.user, bag_profile=a.bag).run(isaac_path=None)
            return
        todo = params.cell(choice.robot, choice.world)
        if is_ready(todo):
            experiment(params, todo, choice.user, bag_profile=a.bag).run(isaac)
        if cell:
            return
        input("Press Enter to go back to the experiments ... ")
