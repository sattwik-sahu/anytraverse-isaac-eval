# Command line

| Command | What |
|---|---|
| `pixi run build` | Build everything, once and after pulling changes |
| `pixi run eval` | Run an experiment |
| `pixi run sim` | Optional: keep a robot and a world open between experiments |
| `pixi run spawn` | Optional: a robot in a world, nothing else ([free canvas](../tutorials/free-canvas.md)) |

Flags go after `--`. `sim`, `spawn` and `eval` never build anything; if something is missing they tell you to run `pixi run build`.

## `pixi run eval`

```bash
pixi run eval [-- --robot NAME --world NAME --bag lite|full --user NAME --experiment NAME]
```

| Flag | Default | Meaning |
|---|---|---|
| `--robot`, `--world` | grid | Always both together: run this one cell, then exit. |
| `--bag lite\|full` | `bag.profile` | Bag profile for every run in this session ([Record a video](../tutorials/full-bag.md)). |
| `--user NAME` | saved name | Evaluator name, asked the first time and saved in `.env`. Written into the bag name, the bag's metadata and the run record. |
| `--experiment NAME` | choose in the list (`populate_history` with `--robot`) | Which experiment ([add your own](../tutorials/add-experiment.md)). |

If `pixi run sim` or `pixi run spawn` is open, `eval` uses it (adding AnyTraverse, Nav2 and Foxglove to a `spawn` for as
long as it runs). Otherwise it loads the robot and world itself and closes them at the end.

## `pixi run sim`

```bash
pixi run sim [-- --robot NAME --world NAME]
```

Loads a robot and a world (grid if you don't name them) with AnyTraverse, Nav2 and Foxglove, and keeps them open until
++ctrl+c++. Use it to drive around with the Foxglove Teleop panel, or to run several experiments without reloading.

!!! info "Every `eval` on an open sim starts fresh"
    The robot goes back to the start, the costmaps are cleared and AnyTraverse restarts, so it has no memory of earlier
    runs. Only one simulation can be open at a time.

## `pixi run spawn`

```bash
pixi run spawn [-- --robot NAME --world NAME]
```

Loads a robot and a world and keeps them open: the robot's topics and Isaac Sim's ROS 2 services only, for your own
ROS 2 nodes. Needs no docker images. See [Use the sim without AnyTraverse](../tutorials/free-canvas.md).

## Other tasks

| Task | Who | What |
|---|---|---|
| `pixi run test` | developers | Unit tests (params, names, records, bag profiles). |
| `pixi run build-ros` | | colcon build of the host packages (`anytraverse_sim_eval`, `isaacsim_bringup`, `anytraverse_msgs`). |
| `pixi run build-images [--force]` | | Builds the docker images that are missing or whose sources changed; `--force` builds all three. |
| `pixi run gen-configs` | maintainer | Regenerates `config/sim/<robot>/` in the containers repo from `specs.yaml` + `robot.json`. |
| `pixi run zenoh` | debugging | A Zenoh router in the foreground (normally started for you when port 7447 is free). |
| `pixi run tools/run_isaac.sh <script> [args]` | maintainer | Runs a script in Isaac Sim's Python with the ROS 2 (Zenoh) environment. |

## Tools

| Command | What |
|---|---|
| `pixi run python tools/render_run_video.py <bag> --out <mp4>` | Cinematic video of a run ([how](../tutorials/full-bag.md#making-the-video)). |
| `pixi run tools/run_isaac.sh isaac/eval_app.py --gui` | Isaac app with a window, waiting for `/load_world` and `/spawn_entities` ([flags](isaac-app.md)). |
| `pixi run tools/run_isaac.sh tools/render_robot_preview.py [robot …]` | Renders `docs/assets/robots/<robot>.jpg` (materials check). |
| `pixi run python tools/docs_tui_screenshots.py` | Re-renders the grid screenshots in these docs. |
