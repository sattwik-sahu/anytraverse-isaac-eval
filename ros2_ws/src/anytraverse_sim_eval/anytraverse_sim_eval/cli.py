"""`pixi run eval`: run experiments (after a one-time `pixi run build`).

First run asks for the evaluator's name (stored in the gitignored .env). Never builds anything: missing docker
images stop it with a pointer to `pixi run build`.
Then: grid -> pick a cell -> run it (runner.Runner) -> back to the grid. `--robot R --world W` skips the grid.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path

from . import records
from .config import Params, read_env, slug, write_env
from .runner import Runner, check_ready, docker_images_missing, log


def ask_identity() -> tuple[str, str]:
    """Evaluator name and Isaac Sim path from .env; asked once on first run."""
    env = read_env()
    name = env.get("EVALUATOR_NAME", "")
    while not name:
        name = input("First run: your name (stored in .env, written into your run records): ").strip()
        try:
            slug(name)
        except ValueError:
            name = ""
    isaac = env.get("ISAACSIM_PATH") or os.environ.get("isaac_sim_package_path", str(Path.home() / "isaacsim"))
    while not (Path(isaac) / "python.sh").exists():
        isaac = input(f"Isaac Sim 6.2 not found at {isaac}. Path to your Isaac Sim folder: ").strip()
    if env.get("EVALUATOR_NAME") != name or env.get("ISAACSIM_PATH") != isaac:
        write_env({"EVALUATOR_NAME": name, "ISAACSIM_PATH": isaac})
    return name, isaac


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--robot")
    ap.add_argument("--world")
    ap.add_argument("--bag", choices=["lite", "full"], help="bag profile for this session (default: bag.profile in params)")
    a = ap.parse_args()
    params = Params.load()
    user, isaac = ask_identity()
    missing = docker_images_missing()
    if missing:
        raise SystemExit(f"docker images not built: {missing}. Run `pixi run build` once, then `pixi run eval`.")
    while True:
        if a.robot and a.world:
            choice = (a.robot, a.world)
        else:
            from .tui import GridApp

            done = records.completed_cells(slug(user))
            choice = GridApp(user, params.robots, list(params.worlds), done).run()
            if choice is None:
                return
        cell = params.cell(*choice)
        problems = check_ready(cell)
        if problems:
            for p in problems:
                log(f"\033[31mcannot run:\033[0m {p}")
        else:
            Runner(params, cell, user, isaac, bag_profile=a.bag).run()
        if a.robot and a.world:
            return
        input("Press Enter to go back to the grid ... ")


if __name__ == "__main__":
    main()
