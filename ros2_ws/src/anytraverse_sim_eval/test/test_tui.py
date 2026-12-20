"""The experiment manager, driven without a terminal."""

import asyncio

from textual.widgets import Input, OptionList

from anytraverse_sim_eval.tui import Choice, Manager

EXPERIMENTS = {"one": ("First", "about one"), "two": ("Second", "about two")}


def drive(app, *steps):
    """Run the app and do the steps: a key, ("text", s) or ("click", selector)."""
    async def go():
        async with app.run_test(size=(120, 40)) as pilot:
            await pilot.pause()
            for s in steps:
                if isinstance(s, str):
                    await pilot.press(s)
                elif s[0] == "text":
                    app.screen.query_one(Input).value = s[1]
                else:
                    await pilot.click(s[1])
                await pilot.pause()
        return app.return_value
    return asyncio.run(go())


def test_first_time_asks_everything():
    app = Manager(["husky", "go1"], ["w1_a", "w2_b"], "", EXPERIMENTS)
    got = drive(app, ("text", "!!"), "enter", ("text", "Ada L"), "enter", "down", "enter", ("click", "#c__go1__w2_b"), "y")
    assert got == Choice("Ada L", "two", "go1", "w2_b")


def test_known_user_change_name_and_back():
    app = Manager(["husky"], ["w1_a"], "Ada", EXPERIMENTS, lambda u, e: {("husky", "w1_a")} if u == "Bob" else set())
    got = drive(app, "u", ("text", "Bob"), "enter", "enter", "escape", "enter", ("click", "#c__husky__w1_a"), "y")
    assert got == Choice("Bob", "one", "husky", "w1_a")


def test_running_sim_needs_no_grid_and_sim_needs_only_the_grid():
    assert drive(Manager(["husky"], ["w1_a"], "Ada", EXPERIMENTS, cell=("husky", "w1_a")), "enter") == \
        Choice("Ada", "one", "husky", "w1_a")
    assert drive(Manager(["husky"], ["w1_a"]), ("click", "#c__husky__w1_a"), "y") == Choice("", "", "husky", "w1_a")
    assert drive(Manager(["husky"], ["w1_a"]), "q") is None
