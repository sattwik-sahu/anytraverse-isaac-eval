"""Render the experiment manager (TUI) to SVG for the docs: pixi run python tools/docs_tui_screenshots.py

Writes docs/assets/tui/: name.svg, experiments.svg, grid.svg and grid-confirm.svg (two cells done, one selected).
"""

import asyncio
from pathlib import Path

from anytraverse_sim_eval.cli import EXPERIMENTS
from anytraverse_sim_eval.config import Params
from anytraverse_sim_eval.tui import Manager

OUT = Path(__file__).resolve().parents[1] / "docs" / "assets" / "tui"
DONE = {("warthog", "w1_subtropical_wet"), ("husky", "w1_subtropical_wet")}


async def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    p = Params.load()
    app = Manager(p.robots, list(p.worlds), "", {e.name: (e.title, e.description) for e in EXPERIMENTS.values()},
                  lambda user, experiment: DONE)
    async with app.run_test(size=(120, 32)) as pilot:
        async def shoot(name: str) -> None:
            await pilot.pause()
            app.save_screenshot(filename=f"{name}.svg", path=str(OUT))

        await pilot.pause()
        await pilot.press(*"Ada")
        await shoot("name")
        await pilot.press("enter")
        await shoot("experiments")
        await pilot.press("enter")
        await shoot("grid")
        await pilot.click("#c__go1__w5_scrubland_windy")
        await shoot("grid-confirm")


asyncio.run(main())
