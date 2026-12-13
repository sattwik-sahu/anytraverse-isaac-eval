# Command line

## `pixi run eval`

```bash
pixi run eval [-- --robot NAME --world NAME] [-- --bag lite|full]
```

| Flag | Default | Meaning |
|---|---|---|
| `--robot NAME` | grid | Together with `--world`: skip the grid, run this one cell, then exit. |
| `--world NAME` | grid | See `--robot`. |
| `--bag lite\|full` | `bag.profile` | Bag profile for every run in this session ([Record a video](../tutorials/full-bag.md)). |

Arguments after `--` go to the eval program (pixi's own flags come before it).

!!! note "`eval` builds nothing"
    It asks for the name and Isaac Sim path if `.env` doesn't have them, then opens the grid. If the ROS packages
    or the docker images are missing it stops and tells you to run `pixi run build`.

## Other tasks

| Task | Who | What |
|---|---|---|
| `pixi run test` | developers | Unit tests (params, names, records, bag profiles). |
| `pixi run build` | everyone, once | `build-ros` + `build-images`. Run again after pulling changes. |
| `pixi run build-ros` | | colcon build of the host packages (orchestrator, `isaacsim_bringup`, `anytraverse_msgs`). |
| `pixi run build-images [--force]` | | Builds missing eval docker images with the `default` buildx builder; `--force` rebuilds all three. |
| `pixi run gen-configs` | maintainer | Regenerates `config/sim/<robot>/` in the containers repo from `specs.yaml` + `robot.json`. |
| `pixi run zenoh` | debugging | A Zenoh router in the foreground (eval starts one itself when port 7447 is free). |
| `pixi run tools/run_isaac.sh <script> [args]` | maintainer | Runs a script in Isaac Sim's Python with the ROS 2 (Zenoh) environment. |

## Debug tools

| Command | What |
|---|---|
| `pixi run tools/run_isaac.sh isaac/eval_app.py --gui` | Isaac app with a window, waiting for `/load_world` and `/spawn_entities` ([flags](isaac-app.md)). |
| `pixi run ros2 run anytraverse_sim_eval sim_smoke --world W --robot R [--start s1] [--teleport-after S]` | Loads a world, spawns a robot and plays, without the rest of the stack (Isaac app must be running). |
| `pixi run tools/run_isaac.sh tools/render_robot_preview.py [robot …]` | Renders `docs/assets/robots/<robot>.jpg` (materials check). |
| `pixi run python tools/docs_tui_screenshots.py` | Re-renders the grid screenshots in these docs. |
