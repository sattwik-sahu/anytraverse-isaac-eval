# Experiment: `params/experiment.yaml`

The only file an experiment designer edits. It defines the grid (robots × worlds), the prompts, the lap protocol,
the simulation rates and what goes into the bag.

## `robots`

```yaml
robots: [jackal, husky, warthog, scout_mini, spot, go2]
```

| Key | Type | Meaning |
|---|---|---|
| `robots` | list of names | Grid rows, in this order. Each name must have a built robot in `assets/robots/share/anytraverse_sim_robots/<name>/` and configs in `config/sim/<name>/` (containers repo). |

## `worlds`

```yaml
worlds:
  w5_scrubland_windy:
    pair: [s1, g1]
    init_prompt: "dirt: 1; gravel: 1; sand: 1; bush: -1; tree: -1; boulder: -1; rock: -1"
```

Grid columns, in this order. One entry per world folder in `assets/worlds/`.

| Key | Type | Default | Meaning |
|---|---|---|---|
| `pair` | `[start, goal]` | required | Spawn and goal point names from `assets/worlds/<world>/nav/experiments.yaml` (`s1`…`s8`, `g1`…`g8`). The robot starts at `start`, facing the yaw stored there. |
| `init_prompt` | string | global `init_prompt` | AnyTraverse's starting preferences in this world. See [Change the prompts](../tutorials/prompts.md). |

!!! info "One pair per world"
    Each world runs one start→goal pair, so all robots and evaluators drive the same route. To compare another
    route, change `pair` before the study starts.

## `init_prompt`

| Key | Type | Meaning |
|---|---|---|
| `init_prompt` | string `"<what>: <weight>; …"` | Fallback prompt for worlds without their own `init_prompt`. Weights from -1 (avoid) to 1 (drive on). |

## `protocol`

How one experiment (one grid cell) runs.

| Key | Unit | Default | Meaning |
|---|---|---|---|
| `laps` | count | `2` | Start→goal runs per experiment. Between laps: teleport to start, clear costmaps, keep AnyTraverse's history. |
| `prestart_wait_s` | s (sim) | `10` | Pause before each lap, so the robot settles and AnyTraverse publishes a fresh map. |
| `lap_timeout_s` | s (sim) | `900` | A lap that hasn't reached the goal by then ends as `timeout`. |
| `goal_tolerance_m` | m | `1.5` | Goal reached when the robot base is this close (xy distance). Nav2's own tolerance is 0.5 m; the orchestrator decides first. |
| `stuck_timeout_s` | s (sim) | `180` | A lap ends as `stuck` if the robot moved less than `stuck_radius_m` in this long. Time while an HOC is pending isn't counted. |
| `stuck_radius_m` | m | `0.5` | See `stuck_timeout_s`. |
| `flip_angle_deg` | deg | `60` | A lap ends as `flipped` when roll or pitch exceeds this. |

!!! note "Sim time"
    All times are on the simulation clock (`/clock`). A slower machine runs slower than real time but gets the
    same budget, so results are comparable across machines.

## `sim`

Passed to the Isaac Sim app ([details](isaac-app.md)).

| Key | Unit | Default | Meaning |
|---|---|---|---|
| `physics_hz` | Hz | `60` | Physics rate for wheeled robots. Legged robots override it with their policy's rate (Spot 500, Go2 200). |
| `render_hz` | Hz | `20` | App frame rate = camera publish rate (onboard + follow camera). Lower = faster sim. |
| `follow_cam_res` | `WxH` | `640x480` | Follow camera resolution. The onboard camera is set in [specs.yaml](robots.md) (640×480). |

!!! tip "Speed"
    Most of the cost is rendering, which happens `render_hz` times per sim second. If your machine runs below real
    time (compare `sim_time_s` with `wall_time_s` of a lap in the run record), lowering `render_hz` helps most. AnyTraverse then gets fewer
    camera frames per second.

## `bag`

What `ros2 bag record` writes into `data/bags/<run>/` (MCAP, zstd).

| Key | Type | Default | Meaning |
|---|---|---|---|
| `profile` | `lite` \| `full` | `lite` | `lite` records `topics`; `full` records `topics` + `full_topics`. Override per session with `--bag full`. |
| `topics` | list | see file | Always recorded. `{robot}` is replaced by the robot name. |
| `full_topics` | list | lidar points, global costmap | Added with `profile: full`. |

Default `topics`:

| Topic | What |
|---|---|
| `/clock`, `/tf`, `/tf_static`, `/odom` | time, transforms, ground-truth odometry |
| `/{robot}/robot_description`, `/{robot}/joint_states` | robot model and joint angles (3D view) |
| `/{robot}/cmd_vel` | velocity sent to the robot (after AnyTraverse's gating) |
| `/{robot}/camera/camera_info`, `/{robot}/camera/image_raw/compressed` | onboard camera (JPEG) |
| `/{robot}/follow_cam/image_raw/compressed` | follow camera (JPEG) |
| `/trav_map/compressed`, `/unc_map/compressed` | AnyTraverse traversability and uncertainty maps (PNG) |
| `/state` | AnyTraverse state (`hoc_req`, traversal state) |
| `/cmd_vel`, `/plan`, `/local_costmap/costmap` | Nav2 output, global plan, local costmap |
| `/eval/events` | lap start/end events from the orchestrator (JSON strings) |
| `/human_call/log` | every HOC sent from the panel |

!!! danger "Bags are never committed"
    `data/bags/` is gitignored. See [Send your results](../tutorials/send-results.md).
