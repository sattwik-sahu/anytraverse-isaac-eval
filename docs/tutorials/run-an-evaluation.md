# Run an evaluation

```bash
pixi run eval
```

## 1. The grid

Rows are robots, columns are worlds. **Green ■** = a cell you already completed, **□** = not yet. The count in
the header is yours only: every evaluator has their own grid.

![Experiment grid](../assets/tui/grid.svg)

Click a cell. A confirm line appears below the grid. Press ++y++ to start, ++n++ / ++esc++ to cancel, ++q++ to quit.

![A cell selected](../assets/tui/grid-confirm.svg)

!!! tip "Re-running a completed cell"
    Allowed: the confirm line says *again*, and the new run gets its own bag and record. The grid only shows
    whether at least one run of that cell completed.

## 2. Bring-up (automatic)

The terminal logs each step. You don't have to do anything:

| Step | What happens |
|---|---|
| Zenoh router | `rmw_zenohd` on port 7447, unless one is already running |
| Isaac Sim | headless, `isaac/eval_app.py`; the onboard camera, follow camera and lidar publish on `/<robot>/…` |
| Containers | AnyTraverse, Nav2, Foxglove bridge (`docker/compose.sim.yaml`), with this robot's configs and this world's init prompt |
| World + robot | the world is loaded, the robot spawned at the start pose and the sim played |
| Helpers | robot_state_publisher, `map → odom` transform, JPEG/PNG compression for images and maps |
| Ready checks | waits for TF, the Nav2 action server and the first `/trav_map` |

!!! note "The first experiment is slower"
    AnyTraverse downloads its model weights into the `anytraverse-hf-cache` volume the first time. The wait
    for `/trav_map` can take several minutes.

## 3. Foxglove

The terminal prints three things, then waits for ++enter++:

```text
 Open Foxglove  (https://app.foxglove.dev or the desktop app)
   1. Open connection -> Foxglove WebSocket -> ws://localhost:8765
   2. Layout -> Import from file:  /…/config/sim/<robot>/foxglove_layout.json
   3. Once only: install the HOC panel extension (drag & drop / double-click):  /…/foxglove/anytraverse-hoc-panel.foxe
```

The layout is made for each robot. It shows:

- **center**: the follow camera, and the onboard camera with the traversability overlay;
- **3D**: the robot model, lidar, local/global costmaps and the Nav2 plan;
- **side**: the HOC panel, AnyTraverse's state, the traversability/uncertainty maps and the velocity plots.

!!! warning "Web app and local extensions"
    The Foxglove web app may refuse local `.foxe` extensions without an organisation seat. The **desktop app**
    always accepts them (double-click the file, or drag it onto the window).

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

4. the robot is teleported back to the start, its velocities zeroed (legged robots stand back up), and both
   costmaps cleared. Nothing is restarted, so **AnyTraverse keeps its history**.

![Follow camera](../assets/gifs/scout_v2_w5_follow_cam.gif){ width="640" }

!!! info "Times are sim time"
    Timeouts use the simulation clock, so a slower machine gets the same budget. Legged robots run physics at
    their policy's rate (Spot 500 Hz, Go2 200 Hz) and therefore run slower than real time.

## 5. The end

```text
recording -> data/bags/<you>__<world>__<robot>__<time>
metadata -> data/runs/<you>__<world>__<robot>__<time>.json; bag -> data/bags/<…>
```

Everything is torn down and you're back at the grid with the cell now green (if all laps ran). ++ctrl+c++
at any point also tears everything down and writes the record with status `aborted`.

Next: [Send your results](send-results.md).
