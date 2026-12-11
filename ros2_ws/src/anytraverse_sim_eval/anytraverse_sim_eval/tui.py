"""Experiment picker: a robots x worlds grid. ■ (green) = you completed it, □ = not yet. Click a cell, confirm with y."""

from __future__ import annotations

from textual.app import App, ComposeResult
from textual.binding import Binding
from textual.containers import Grid
from textual.widgets import Button, Footer, Header, Label, Static


class GridApp(App[tuple[str, str] | None]):
    """Returns the chosen (robot, world), or None if the evaluator quits."""

    CSS = """
    Grid { grid-gutter: 0 1; height: auto; margin: 1 2; }
    .hdr { content-align: center middle; width: 100%; height: 3; text-style: bold; }
    Button { width: 100%; min-width: 6; }
    Button.done { color: $success; text-style: bold; }
    #confirm { margin: 1 2; height: 3; text-style: bold; }
    """
    BINDINGS = [Binding("y", "confirm", "run selected"), Binding("n,escape", "cancel", "cancel"),
                Binding("q", "quit_app", "quit")]

    def __init__(self, user: str, robots: list[str], worlds: list[str], done: set[tuple[str, str]]) -> None:
        super().__init__()
        self.user, self.robots, self.worlds, self.done = user, robots, worlds, done
        self.selected: tuple[str, str] | None = None
        self.title = f"AnyTraverse sim evaluation - {user}"
        self.sub_title = f"{len(done)}/{len(robots) * len(worlds)} completed"

    def compose(self) -> ComposeResult:
        yield Header()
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
        yield Static("Click a cell to run that robot in that world.", id="confirm")
        yield Footer()

    def on_button_pressed(self, event: Button.Pressed) -> None:
        _, r, w = event.button.id.split("__", 2)
        self.selected = (r, w)
        again = " (already completed: runs again)" if (r, w) in self.done else ""
        self.query_one("#confirm", Static).update(f"Run [b]{r}[/b] in [b]{w}[/b]{again}?  [b]y[/b] = start, n = cancel")

    def action_confirm(self) -> None:
        if self.selected:
            self.exit(self.selected)

    def action_cancel(self) -> None:
        self.selected = None
        self.query_one("#confirm", Static).update("Click a cell to run that robot in that world.")

    def action_quit_app(self) -> None:
        self.exit(None)
