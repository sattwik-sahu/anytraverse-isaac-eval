"""The commands (after a one-time `pixi run build`; none builds anything):

pixi run spawn  load a robot and a world and keep them open: the robot's topics and Isaac Sim's ROS 2 services only
pixi run sim    the same, with AnyTraverse, Nav2 and Foxglove
pixi run eval   run an experiment: in the open simulation if there is one (adding AnyTraverse and Nav2 to a bare
                `spawn` while it runs), else in its own (which closes afterwards)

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


def is_ready(cell: Cell, stack: bool = True) -> bool:
    """Prints what is missing for this cell, if anything."""
    problems = check_ready(cell, stack)
    for p in problems:
        log(f"\033[31mcannot run:\033[0m {p}")
    return not problems


def sim_main() -> None:
    """`pixi run sim`: robot + world + AnyTraverse stack, kept open."""
    keep_open("sim", "Load a robot and a world with AnyTraverse, Nav2 and Foxglove, and keep them open.", stack=True)


def spawn_main() -> None:
    """`pixi run spawn`: robot + world only, kept open."""
    keep_open("spawn", "Load a robot and a world and keep them open: the robot's ROS 2 topics and Isaac Sim's ROS 2 "
              "services, nothing else.", stack=False)


def canvas_help(session: Session) -> str:
    """The robot's topics and the simulator's services, as they are right now."""
    node = session.ros.node
    time.sleep(2.0)                             # let discovery settle
    r = session.robot.name
    topics = sorted(f"{n}  [{', '.join(t)}]" for n, t in node.get_topic_names_and_types()
                    if n.startswith(f"/{r}/") or n in ("/odom", "/tf", "/tf_static", "/clock"))
    services = sorted(f"{n}  [{', '.join(t)}]" for n, t in node.get_service_names_and_types()
                      if not n.rsplit("/", 1)[-1].endswith(("_parameters", "_parameter_types", "_parameters_atomically",
                                                             "type_description")))
    lines = ["", "\033[1m Topics\033[0m", *[f"   {t}" for t in topics], "", "\033[1m Services\033[0m",
             *[f"   {s}" for s in services], "",
             f" Drive it: publish geometry_msgs/Twist on /{r}/cmd_vel. Your ROS 2 nodes need Jazzy with",
             " RMW_IMPLEMENTATION=rmw_zenoh_cpp (already set in `pixi shell`); the Zenoh router is localhost:7447.", ""]
    return "\n".join(lines)


def keep_open(owner: str, description: str, stack: bool) -> None:
    """`pixi run sim` / `pixi run spawn`: open a session and keep it open until Ctrl+C."""
    ap = argparse.ArgumentParser(prog=f"pixi run {owner}", description=description)
    ap.add_argument("--robot")
    ap.add_argument("--world")
    a = ap.parse_args()
    params, isaac = Params.load(), isaac_path()
    check_args(params, a.robot, a.world)
    if stack:
        check_images()
    if Session.running() is not None:
        raise SystemExit("a simulation is already running: stop it first (Ctrl+C in its terminal)")
    choice = Choice("", "", a.robot, a.world) if a.robot else Manager(params.robots, list(params.worlds)).run()
    if choice is None:
        return
    cell = params.cell(choice.robot, choice.world)
    if not is_ready(cell, stack):
        raise SystemExit(1)
    log_dir = logs_dir() / f"{owner}__{cell.world}__{cell.robot}__{dt.datetime.now():%Y%m%d-%H%M%S}"
    log(f"logs: {log_dir}")
    session = None
    try:
        session = Session.open(params, cell, isaac, log_dir, owner=owner, stack=stack)
        print(foxglove_help(cell.robot) if stack else canvas_help(session))
        session.disconnect()
        use = "your own ROS 2 nodes, or `pixi run eval`," if not stack else "`pixi run eval`"
        log(f"\033[1;32mready\033[0m: {cell.robot} in {cell.world}. Use {use} in another terminal. Ctrl+C here stops it.")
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
        if running["owner"] == "eval":
            raise SystemExit("another `pixi run eval` is running: wait for it or stop it first")
        open_cell = Cell(**running["cell"])
        if cell not in (None, (open_cell.robot, open_cell.world)):
            raise SystemExit(f"the running simulation has {open_cell.robot} in {open_cell.world}. Stop it (Ctrl+C in its "
                             "terminal) to use another robot or world.")
        cell = (open_cell.robot, open_cell.world)
        if not running.get("stack", True):
            check_images()
            if not is_ready(open_cell):
                raise SystemExit(1)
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
