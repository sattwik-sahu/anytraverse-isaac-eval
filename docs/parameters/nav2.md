# Nav2 + AnyTraverse configs

Each robot has a folder in the containers submodule:

```text
external/anytraverse-ros-containerized/config/sim/<robot>/
├── nav2_params.yaml        # Nav2 (navigation container)
├── anytraverse.yaml        # AnyTraverse + vel_gating (perception container)
├── pipelines/              # AnyTraverse model pipelines
└── anytraverse_<robot>.json # Foxglove layout for this robot (Foxglove shows the file name)
```

They're **generated** by `pixi run gen-configs` (`tools/gen_sim_configs.py`) from the real Warthog config
(`config/warthog/`), the robot's `nav:` block in [specs.yaml](robots.md#nav) and its `robot.json`.

!!! warning "Don't hand-edit the generated files"
    `gen-configs` overwrites them. Change the template (`config/warthog/`), `specs.yaml` or the generator, then
    regenerate and commit the submodule.

## What changes from the Warthog template

### All nodes

| Parameter | Value |
|---|---|
| `use_sim_time` | `true` everywhere |
| `bt_navigator.global_frame` | `map` |
| `bt_navigator` tree | Nav2's stock `navigate_to_pose_w_replanning_and_recovery.xml` (clear costmaps, spin, wait, back up) |
| `docking_server.fixed_frame` | `odom` |

### Controller (MPPI)

| Parameter | Value |
|---|---|
| `goal_checker.xy_goal_tolerance` | `0.5` m (the orchestrator's `goal_tolerance_m` = 1.5 m ends the lap first) |
| `controller_frequency` | `20` Hz = 1 / `model_dt` = odometry rate |
| `progress_checker` | `0.5` m in `15` s, then recovery |
| `FollowPath.motion_model` | `DiffDrive`, also for the dogs: the only camera looks forward, so no sidestepping |
| `FollowPath.open_loop` | `true` (see [Tuning notes](#tuning-notes)) |
| `vx_max`, `wz_max` | from `nav:`; `vy_max` is `0` |
| `ax_max`, `az_max` | `2.0` m/s², `3.0` rad/s², the same as the velocity smoother |
| `vx_min` | `-0.35` |
| `vx_std`, `vy_std`, `wz_std` | `0.3`, `0`, `0.4` |
| `enforce_path_inversion` | `true`, `inversion_xy_tolerance` `0.3` m, `inversion_yaw_tolerance` `0.4` rad: drive up to the point where the plan reverses |
| `PathAngleCritic.mode` | `2`: follow the plan's own headings, so a reverse part is driven backwards |
| `prune_distance` | `max(1.7, vx_max × horizon + 0.5)` m (horizon = `time_steps × model_dt`) |

### Velocity smoother

| Parameter | Value |
|---|---|
| `max_velocity` | `[vx_max, 0, wz_max]` |
| `min_velocity` | `[-0.35, 0, -wz_max]` |
| `max_accel` / `max_decel` | `[±2.0, 0, ±3.0]` |
| `deadband_velocity` | `[0.02, 0, 0.01]` |

### Planner (Smac Hybrid-A*)

| Parameter | Value |
|---|---|
| `motion_model_for_search` | `REEDS_SHEPP` (may plan backwards) |
| `reverse_penalty` | `5.0`: a metre backwards costs as much as five forwards, so it only backs out where it can't turn |
| `change_penalty` | `0.2` |
| `minimum_turning_radius` | `nav.turning_radius` |

### Costmaps

| | Global | Local |
|---|---|---|
| `global_frame` | `map` | `odom` |
| `rolling_window` | `false` | `true` |
| size | the whole world (static) | 20 × 20 m, larger for fast robots: `2 × (vx_max × horizon + 2 m)` (Warthog 28 m) |
| `footprint` | from `robot.json` | same |
| `inflation_radius` | circumscribed radius of the footprint + 1.0 m | same |
| `cost_scaling_factor` | `2.0` | same |

The `segmentation_layer` (AnyTraverse's traversability in the costmap) gets:

| Parameter | Value |
|---|---|
| `pointcloud_topic` | `/<robot>/lidar/points` |
| `segmentation_topic` | `/trav_map` |
| `camera_info_topic` | `/<robot>/camera/camera_info` |
| `camera_optical_frame` | `camera_optical_frame` (explicit; see [Semantic layer fixes](../reference/semantic-layer.md)) |
| `tile_map_decay_time` | `120` s: what the camera saw stays in the costmap (odometry has no drift here) |
| `obstacle.dominant_priority` | `true`: the newest look at a cell decides |
| `obstacle.min_points_per_tile` | `4` |
| `drop_fill_distance` | `2.0` m: also block the hidden near edge of a ditch ([why](../reference/semantic-layer.md#3-ditches-were-only-marked-at-the-far-wall)) |
| `footprint_clearing_enabled`, `footprint_clearing_padding` | `true`, `0.15` m: the ground under the robot is free |

The same for every robot; only topics differ.

### AnyTraverse (`anytraverse.yaml`)

Copied unchanged except:

| Parameter | Value |
|---|---|
| `anytraverse.topic.image` | `/<robot>/camera/image_raw` |
| `vel_gating.cmd_vel_topic.out` | `/<robot>/cmd_vel_auto` (Nav2's `/cmd_vel` → gated → `twist_mux` → robot) |

The init prompt isn't in this file: the orchestrator passes it at launch
(`init_prompt:=…`, see [prompts](../tutorials/prompts.md)).

### Foxglove layout

Built from `foxglove/layout_template.json` (exported from Foxglove with Go1): `/go1/…` topics become `/<robot>/…`.
One tab has the follow camera (costmap and yellow plan drawn on it) and the onboard camera with the traversability
overlay; the other has the 3D panel (robot model, lidar, costmaps, plan). Around them: Teleop
(`/<robot>/cmd_vel_teleop`), velocity plots, AnyTraverse state and the HOC panel. To change it, edit the layout in
Foxglove with Go1, export it over the template and run `pixi run gen-configs`.

## Tuning notes

What went wrong in the first laps, and what fixed it. Most of it applies to real robots too.

| Symptom | Cause | Fix |
|---|---|---|
| Wheeled robot doesn't turn at low yaw rates; wheels spin at the right speeds | Skid-steer: the tyres must scrub sideways to turn. With a wheelbase as long as the track, scrub cancels the turning moment | A yaw-rate loop below Nav2 (`isaac/skid_steer.py` here). On a real robot: close the loop on the gyro in the base controller, or raise `wheel_separation_multiplier` |
| Robot stops on a small bump; MPPI keeps asking for 0.1 m/s | By default MPPI starts from the *measured* speed and adds at most `a_max × model_dt` per cycle. A robot that doesn't react to 0.1 m/s is never asked for more | `open_loop: true` |
| "No valid path" next to obstacles | Inflation radius smaller than the circumscribed radius of the footprint | `inflation_radius` ≥ circumscribed radius |
| The plan goes straight through rocks the robot has just seen | The semantic layer forgot cells after 3 s, so everything outside the camera view was free again | `tile_map_decay_time: 120`. On a real robot odometry drifts: try about 30 s |
| "Start occupied", no plan | With a long memory a remembered obstacle ends up under the robot | `footprint_clearing_enabled` |
| Squeezes through narrow gaps instead of going round | Cost drops to zero right next to an obstacle | Wider inflation (+1 m) with a gentle slope (`cost_scaling_factor: 2`) |
| Can't get out of a dead end | The planner could only plan forwards | `REEDS_SHEPP` with a high `reverse_penalty`, plus the two MPPI settings above |
| Planned turns get cut | MPPI and the velocity smoother had different acceleration limits | Same limits in both |
| Stuck robot waits two minutes | Progress checker allowed 120 s | 0.5 m in 15 s, then Nav2's recovery tree |
| Legged robot stands still at small commands | Its policy earns almost full reward for standing | The app scales small non-zero commands up ([policies](policies.md)) |
