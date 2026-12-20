# Environment

## `.env` (per evaluator, gitignored)

Written by `pixi run eval` (or `sim`) on the first run. Edit it by hand to change a value.

```bash title=".env"
# local, gitignored: written by `pixi run eval`
EVALUATOR_NAME="Ada Lovelace"
ISAACSIM_PATH="/home/ada/isaacsim"
```

| Key | Meaning |
|---|---|
| `EVALUATOR_NAME` | Your name, asked the first time (change it with ++u++ in the experiment manager). As it appears in run records (`user`). Its slug (`ada-lovelace`) starts every run id and bag name, and decides which grid cells are yours. |
| `ISAACSIM_PATH` | Folder of the standalone Isaac Sim 6.2.0 (contains `python.sh`). Default `~/isaacsim`. |

!!! warning "Changing your name"
    The grid shows the cells completed under your **current** name. If you change `EVALUATOR_NAME`, your
    earlier runs no longer show up as yours.

## Shell variables you may set

| Variable | Default | Meaning |
|---|---|---|
| `ROS_DOMAIN_ID` | `0` (pixi) | ROS domain for the host and the containers. Change it if another ROS system shares the machine. |
| `OFFLINE` | `0` | `1` makes AnyTraverse use only cached model weights (no internet). The cache must already be filled. |
| `RMW_IMPLEMENTATION` | `rmw_zenoh_cpp` (pixi) | Don't change: everything talks through the Zenoh router on `tcp/127.0.0.1:7447`. |

## Set by `pixi run sim` / `eval` for `docker/compose.sim.yaml`

You never set these yourself. They're listed so the compose file can be read and debugged.

| Variable | Value |
|---|---|
| `CONFIG_DIR` | `external/anytraverse-ros-containerized/config/sim/<robot>` (absolute): mounted into AnyTraverse (`/ws/config`) and Nav2 (`nav2_params.yaml`) |
| `INIT_PROMPT` | the cell's init prompt ([prompts](../tutorials/prompts.md)) |
| `ROBOTS_DIR` | `assets/robots` (absolute): mounted into the Foxglove bridge so it can serve meshes (`package://anytraverse_sim_robots/…`) |

## Docker volume

| Volume | Content |
|---|---|
| `anytraverse-hf-cache` | AnyTraverse model weights (Hugging Face cache), downloaded on the first run. Survives `compose down`. To copy it to an offline machine: `docker run --rm -v anytraverse-hf-cache:/c -v $PWD:/o alpine tar czf /o/hf.tgz -C /c .` |

## Ports

| Port | Service |
|---|---|
| 7447 (tcp) | Zenoh router (`rmw_zenohd`) |
| 8765 | Foxglove bridge (`ws://localhost:8765`) |
