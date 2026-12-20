"""The two commands (after a one-time `pixi run build`; neither builds anything):

pixi run sim    load a robot and a world and keep them open, with AnyTraverse, Nav2 and Foxglove
pixi run eval   run an experiment: in the open sim if there is one, else in its own (which closes afterwards)

Both show the robots x worlds grid unless --robot and --world are given. `eval` asks for the evaluator's name (Enter =
same person as last time, kept in the gitignored .env); it goes into the bag name, its metadata and the run record.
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
from .laps import Laps
from .session import Session, check_ready, docker_images_missing, foxglove_help, log, logs_dir

EXPERIMENTS: dict[str, type[Experiment]] = {e.name: e for e in (Laps,)}


def ask_name(name: str | None) -> str:
    """Evaluator name: asked unless given."""
    last = read_env().get("EVALUATOR_NAME", "")
    while True:
        name = name or input(f"Evaluator name{f' [{last}]' if last else ''}: ").strip() or last
        try:
            slug(name)
            break
        except ValueError:
            name = None
    if name != last:
        write_env({"EVALUATOR_NAME": name})
    return name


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


def pick_cell(params: Params, robot: str | None, world: str | None, title: str, done: set[tuple[str, str]]) -> Cell | None:
    """The cell given by --robot and --world, or chosen in the grid; None if the user quits or it can't run."""
    if robot and world:
        for kind, name, known in (("robot", robot, params.robots), ("world", world, list(params.worlds))):
            if name not in known:
                raise SystemExit(f"unknown {kind} {name!r}. Choose one of: {', '.join(known)}")
        choice = (robot, world)
    else:
        from .tui import GridApp

        choice = GridApp(title, params.robots, list(params.worlds), done).run()
        if choice is None:
            raise SystemExit
    cell = params.cell(*choice)
    problems = check_ready(cell)
    for p in problems:
        log(f"\033[31mcannot run:\033[0m {p}")
    return None if problems else cell


def sim_main() -> None:
    """`pixi run sim`."""
    ap = argparse.ArgumentParser(prog="pixi run sim", description="Load a robot and a world and keep them open.")
    ap.add_argument("--robot")
    ap.add_argument("--world")
    a = ap.parse_args()
    params, isaac = Params.load(), isaac_path()
    check_images()
    if Session.running() is not None:
        raise SystemExit("a simulation is already running: stop it first (Ctrl+C in its terminal)")
    cell = pick_cell(params, a.robot, a.world, "load a robot and a world", set())
    if cell is None:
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
    ap.add_argument("--user", help="evaluator name (default: ask)")
    ap.add_argument("--experiment", choices=list(EXPERIMENTS), default=Laps.name)
    ap.add_argument("--robot")
    ap.add_argument("--world")
    ap.add_argument("--bag", choices=["lite", "full"], help="bag profile for this session (default: bag.profile in params)")
    a = ap.parse_args()
    params, experiment = Params.load(), EXPERIMENTS[a.experiment]
    running = Session.running()
    if running is not None:
        if running["owner"] != "sim":
            raise SystemExit("another `pixi run eval` is running: wait for it or stop it first")
        cell = Cell(**running["cell"])
        if (a.robot or cell.robot, a.world or cell.world) != (cell.robot, cell.world):
            raise SystemExit(f"the running simulation has {cell.robot} in {cell.world}. Stop it (Ctrl+C in its terminal) "
                             "to use another robot or world.")
        log(f"using the running simulation: {cell.robot} in {cell.world}")
        experiment(params, cell, ask_name(a.user), bag_profile=a.bag).run(isaac_path=None)
        return
    user, isaac = ask_name(a.user), isaac_path()
    check_images()
    while True:
        cell = pick_cell(params, a.robot, a.world, user, records.completed_cells(slug(user), a.experiment))
        if cell is not None:
            experiment(params, cell, user, bag_profile=a.bag).run(isaac)
        if a.robot and a.world:
            return
        input("Press Enter to go back to the grid ... ")
