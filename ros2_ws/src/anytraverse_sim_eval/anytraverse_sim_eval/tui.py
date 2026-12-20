"""The experiment manager: who are you (first time only) -> which experiment -> which robot in which world.

`pixi run eval` shows all of it, `pixi run sim` only the robots x worlds grid. In the grid, ■ (green) = you completed it,
□ = not yet.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from rich.text import Text
from textual import on, work
from textual.app import App, ComposeResult
from textual.binding import Binding
from textual.containers import Grid, Vertical
from textual.screen import Screen
from textual.widgets import Button, Footer, Header, Input, Label, OptionList, Static
from textual.widgets.option_list import Option

from .config import slug

Cells = set[tuple[str, str]]
CHANGE_NAME = "<change name>"      # not a valid experiment name


@dataclass(frozen=True)
class Choice:
    """What the user picked. `experiment` is empty for `pixi run sim`, robot and world if the running sim decides."""

    user: str
    experiment: str
    robot: str
    world: str


class NameScreen(Screen[str | None]):
    """Asks for the evaluator's name."""

    BINDINGS = [Binding("escape", "dismiss(None)", "quit")]

    def __init__(self, name: str) -> None:
        super().__init__()
        self.last = name

    def compose(self) -> ComposeResult:
        yield Header()
        with Vertical(classes="page"):
            yield Label("What is your name?", classes="title")
            yield Static("It goes into your bags and run records. You are asked only once.", classes="dim")
            yield Input(value=self.last, placeholder="Ada Lovelace")
            yield Static("", id="problem")
        yield Footer()

    @on(Input.Submitted)
    def submit(self, event: Input.Submitted) -> None:
        name = event.value.strip()
        try:
            slug(name)
        except ValueError:
            self.query_one("#problem", Static).update("Please use at least one letter or digit.")
            return
        self.dismiss(name)


class ExperimentScreen(Screen[str | None]):
    """Lists the experiments: title, and a dim description below it."""

    BINDINGS = [Binding("u", f"dismiss('{CHANGE_NAME}')", "change name"),
                Binding("q,escape", "dismiss(None)", "quit")]

    def __init__(self, user: str, experiments: dict[str, tuple[str, str]]) -> None:
        super().__init__()
        self.user, self.experiments = user, experiments

    def compose(self) -> ComposeResult:
        yield Header()
        with Vertical(classes="page"):
            yield Label(f"Hello {self.user}. Which experiment?", classes="title")
            yield OptionList(*[Option(Text.assemble((title, "bold"), "\n", (about, "dim")), id=name)
                               for name, (title, about) in self.experiments.items()])
        yield Footer()

    @on(OptionList.OptionSelected)
    def chosen(self, event: OptionList.OptionSelected) -> None:
        self.dismiss(event.option.id)


class GridScreen(Screen[tuple[str, str] | None]):
    """Robots x worlds. Click a cell, confirm with y."""

    BINDINGS = [Binding("y", "confirm", "start"), Binding("n", "cancel", "cancel"),
                Binding("q,escape", "dismiss(None)", "back")]

    def __init__(self, title: str, robots: list[str], worlds: list[str], done: Cells) -> None:
        super().__init__()
        self.heading, self.robots, self.worlds, self.done = title, robots, worlds, done
        self.hint = "Click a cell to choose that robot in that world."
        self.selected: tuple[str, str] | None = None

    def compose(self) -> ComposeResult:
        yield Header()
        yield Label(self.heading, classes="title heading")
        grid = Grid(id="grid")
        grid.styles.grid_size_columns = len(self.worlds) + 1
        with grid:
            yield Label("robot \\ world", classes="hdr")
            for w in self.worlds:
                yield Label(w.replace("_", "\n", 1), classes="hdr")
            for r in self.robots:
                yield Label(r, classes="hdr")
                for w in self.worlds:
                    done = (r, w) in self.done
                    yield Button("■" if done else "□", id=f"c__{r}__{w}", classes="done" if done else "")
        yield Static(self.hint, id="confirm")
        yield Footer()

    @on(Button.Pressed)
    def pressed(self, event: Button.Pressed) -> None:
        _, r, w = event.button.id.split("__", 2)
        self.selected = (r, w)
        again = " (already completed: runs again)" if (r, w) in self.done else ""
        self.query_one("#confirm", Static).update(f"Start [b]{r}[/b] in [b]{w}[/b]{again}?  [b]y[/b] = start, n = cancel")

    def action_confirm(self) -> None:
        if self.selected:
            self.dismiss(self.selected)

    def action_cancel(self) -> None:
        self.selected = None
        self.query_one("#confirm", Static).update(self.hint)


class Manager(App[Choice | None]):
    """Returns the user's choice, or None if they quit.

    Args:
        robots, worlds: Axes of the grid.
        user: Known evaluator name, "" to ask.
        experiments: {name: (title, description)}; None = `pixi run sim`, only the grid.
        completed: Cells this user completed in this experiment.
        experiment: Already chosen on the command line.
        cell: Robot and world of the running sim: no grid.
    """

    TITLE = "AnyTraverse experiments"
    CSS = """
    .page { margin: 1 2; height: auto; }
    .title { text-style: bold; margin-bottom: 1; }
    .heading { margin: 1 2 0 2; }
    .dim { color: $text-muted; margin-bottom: 1; }
    #problem { color: $error; }
    OptionList { height: auto; max-height: 100%; }
    Grid { grid-gutter: 0 1; height: auto; margin: 1 2; }
    .hdr { content-align: center middle; width: 100%; height: 3; text-style: bold; }
    Button { width: 100%; min-width: 6; }
    Button.done { color: $success; text-style: bold; }
    #confirm { margin: 1 2; height: 3; text-style: bold; }
    """

    def __init__(self, robots: list[str], worlds: list[str], user: str = "",
                 experiments: dict[str, tuple[str, str]] | None = None,
                 completed: Callable[[str, str], Cells] = lambda user, experiment: set(),
                 experiment: str = "", cell: tuple[str, str] | None = None) -> None:
        super().__init__()
        self.robots, self.worlds, self.user, self.experiments = robots, worlds, user, experiments
        self.completed, self.experiment, self.cell = completed, experiment, cell

    @work
    async def on_mount(self) -> None:
        if self.experiments is None:
            cell = await self.push_screen_wait(GridScreen("Which robot in which world?", self.robots, self.worlds, set()))
            self.exit(cell and Choice("", "", *cell))
            return
        user, ask = self.user, not self.user
        while True:
            if ask:
                name = await self.push_screen_wait(NameScreen(user))
                if name is None and not user:
                    return self.exit(None)
                user, ask = name or user, False
            experiment = self.experiment or await self.push_screen_wait(ExperimentScreen(user, self.experiments))
            if experiment is None:
                return self.exit(None)
            if experiment == CHANGE_NAME:
                ask = True
                continue
            done = self.completed(user, experiment)
            title = f"{self.experiments[experiment][0]}: which robot in which world?  ({len(done)} of " \
                    f"{len(self.robots) * len(self.worlds)} done)"
            cell = self.cell or await self.push_screen_wait(GridScreen(title, self.robots, self.worlds, done))
            if cell is not None:
                return self.exit(Choice(user, experiment, *cell))
            if self.experiment:
                return self.exit(None)
