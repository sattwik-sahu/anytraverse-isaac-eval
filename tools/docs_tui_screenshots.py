"""Render the experiment grid (TUI) to SVG for the docs: pixi run python tools/docs_tui_screenshots.py

Writes docs/assets/tui/grid.svg (fresh evaluator) and grid-confirm.svg (two cells done, one selected).
"""

import asyncio
from pathlib import Path

from anytraverse_sim_eval.config import Params
from anytraverse_sim_eval.tui import GridApp

OUT = Path(__file__).resolve().parents[1] / "docs" / "assets" / "tui"


async def shoot(done: set[tuple[str, str]], click: str | None, name: str) -> None:
    p = Params.load()
    app = GridApp("Ada", p.robots, list(p.worlds), done)
    async with app.run_test(size=(120, 32)) as pilot:
        if click:
            await pilot.click(click)
            await pilot.pause()
        app.save_screenshot(filename=f"{name}.svg", path=str(OUT))


async def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    await shoot(set(), None, "grid")
    done = {("warthog", "w1_subtropical_wet"), ("husky", "w1_subtropical_wet")}
    await shoot(done, "#c__go2__w5_scrubland_windy", "grid-confirm")


asyncio.run(main())
