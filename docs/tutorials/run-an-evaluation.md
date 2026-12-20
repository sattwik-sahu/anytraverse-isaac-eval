# Run an evaluation

```bash
pixi run eval
```

One command does it all: it loads the robot and the world, runs the laps, saves the data and cleans up.

!!! tip "Several runs with the same robot and world?"
    Keep them open and skip the loading. Terminal 1: `pixi run sim`. Terminal 2: `pixi run eval`, as often as you like.
    ++ctrl+c++ in terminal 1 closes the simulation. [Details](../parameters/cli.md#pixi-run-sim)

## 1. The experiment manager

**The first time, enter your name.** It goes into your bags and run records.

![Name](../assets/tui/name.svg)

**Choose an experiment** with ++up++ ++down++ ++enter++ or the mouse. Press ++u++ to change the name.

![Experiments](../assets/tui/experiments.svg)

| Experiment | What it does |
|---|---|
| **Populate History and Re-run** | Drives the same route twice. Lap 1 fills AnyTraverse's memory with your answers; lap 2 shows how many operator calls that memory saves. |

**Choose a robot and a world.** Green ■ = you completed it, □ = not yet.

![Experiment grid](../assets/tui/grid.svg)

Click a cell, then ++y++ to start, ++n++ to cancel, ++esc++ to go back.

![A cell selected](../assets/tui/grid-confirm.svg)

!!! tip "Re-running a completed cell"
    Allowed: the new run gets its own bag and record.

## 2. Bring-up (automatic)

??? info "What starts, in order"

    | Step | What happens |
    |---|---|
    | Zenoh router | `rmw_zenohd` on port 7447, unless one is already running |
    | Isaac Sim | headless `isaac/eval_app.py`; cameras and lidar on `/<robot>/…` |
    | Containers | AnyTraverse, Nav2, Foxglove bridge, with this robot's configs and this world's prompt |
    | World + robot | world loaded, robot spawned at the start, sim playing |
    | Helpers | robot_state_publisher, `map → odom`, image/map compression |
    | Ready checks | TF, the Nav2 action server, the first `/trav_map` |

The very first experiment waits several minutes for AnyTraverse's model download.

## 3. Foxglove

The terminal prints three things, then waits for ++enter++:

```text
 Open Foxglove  (https://app.foxglove.dev or the desktop app)
   1. Open connection -> Foxglove WebSocket -> ws://localhost:8765
   2. Layout -> Import from file:  /…/config/sim/<robot>/anytraverse_<robot>.json
   3. Once only: install the HOC panel extension (drag & drop / double-click):  /…/foxglove/anytraverse-hoc-panel.foxe
```

The per-robot layout shows the cameras (with the traversability overlay), a 3D view (robot, lidar, costmaps,
plan) and a side bar (HOC panel, AnyTraverse state, maps, velocity plots).

!!! warning "Use the desktop app"
    The web app may refuse local `.foxe` extensions without a paid seat; the desktop app always accepts them.

## 4. Laps

Press ++enter++: recording starts. Then, for each lap (`protocol.laps`, default 2):

1. wait `prestart_wait_s` (10 s);
2. Nav2 drives to the goal; AnyTraverse gates the speed and asks for help when unsure ([HOC](hoc.md));
3. the lap ends on one of:

| Result | When |
|---|---|
| `success` | the base is within `goal_tolerance_m` (1.5 m) of the goal |
| `timeout` | `lap_timeout_s` (900 s) of sim time passed |
| `stuck` | moved less than `stuck_radius_m` (0.5 m) in `stuck_timeout_s` (180 s); time waiting for an HOC answer doesn't count |
| `flipped` | roll or pitch above `flip_angle_deg` (60°) |
| `aborted` | you pressed ++ctrl+c++ |

4. the robot is teleported to the start and both costmaps are cleared. Nothing restarts, so **AnyTraverse keeps
   its history**.

!!! info "Times are sim time"
    A slower machine gets the same budget. On an RTX A4500 all robots run at about real time.

## 5. The end

```text
recording -> data/bags/<you>__<world>__<robot>__<time>
metadata -> data/runs/<you>__<world>__<robot>__<time>.json; bag -> data/bags/<…>
```

Then everything shuts down (a sim opened with `pixi run sim` stays open) and the cell turns green if all laps ran. ++ctrl+c++ also shuts down cleanly and
saves the record as `aborted`.

Next: [Send your results](send-results.md).
