# Nav2 + AnyTraverse configs

Each robot has a folder in the containers submodule:

```text
external/anytraverse-ros-containerized/config/sim/<robot>/
├── nav2_params.yaml        # Nav2 (navigation container)
├── anytraverse.yaml        # AnyTraverse + vel_gating (perception container)
├── pipelines/              # AnyTraverse model pipelines
└── foxglove_layout.json    # Foxglove layout for this robot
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
| `docking_server.fixed_frame` | `odom` |

### Controller (MPPI)

| Parameter | Value |
|---|---|
| `goal_checker.xy_goal_tolerance` | `0.5` m (the orchestrator's `goal_tolerance_m` = 1.5 m ends the lap first) |
| `FollowPath.motion_model` | `DiffDrive` (wheeled) / `Omni` (legged) |
| `vx_max`, `vy_max`, `wz_max` | from `nav:` |
| `vx_min` | `-0.35` |
| `vx_std`, `vy_std`, `wz_std` | `0.3`, `0.2` (legged; `0` wheeled), `0.4` |
| `prune_distance` | `max(1.7, vx_max × horizon + 0.5)` m (horizon = `time_steps × model_dt`) |

### Velocity smoother

| Parameter | Value |
|---|---|
| `max_velocity` | `[vx_max, vy_max, wz_max]` |
| `min_velocity` | `[-0.35, -vy_max, -wz_max]` |
| `max_accel` / `max_decel` | `[±2.0, ±2.0 (legged) / 0, ±3.0]` |
| `deadband_velocity` | `[0.05, 0.05 (legged) / 0, 0.01]` |

### Planner (Smac Hybrid-A*)

| Parameter | Value |
|---|---|
| `motion_model_for_search` | `DUBIN` |
| `minimum_turning_radius` | `nav.turning_radius` |

### Costmaps

| | Global | Local |
|---|---|---|
| `global_frame` | `map` | `odom` |
| `rolling_window` | `false` | `true` |
| size | the whole world (static) | 20 × 20 m |
| `footprint` | from `robot.json` | same |
| `inflation_radius` | half width + 0.2 m | same |

The `segmentation_layer` (AnyTraverse's traversability in the costmap) gets:

| Parameter | Value |
|---|---|
| `pointcloud_topic` | `/<robot>/lidar/points` |
| `segmentation_topic` | `/trav_map` |
| `camera_info_topic` | `/<robot>/camera/camera_info` |
| `camera_optical_frame` | `camera_optical_frame` (explicit; see [Semantic layer fixes](../reference/semantic-layer.md)) |

### AnyTraverse (`anytraverse.yaml`)

Copied unchanged except:

| Parameter | Value |
|---|---|
| `anytraverse.topic.image` | `/<robot>/camera/image_raw` |
| `vel_gating.cmd_vel_topic.out` | `/<robot>/cmd_vel` (Nav2's `/cmd_vel` → gated → robot) |

The init prompt isn't in this file: the orchestrator passes it at launch
(`init_prompt:=…`, see [prompts](../tutorials/prompts.md)).

### Foxglove layout

Built from `foxglove/layout_template.json`: topics renamed to `/<robot>/…`, the follow camera and the onboard
camera with the traversability overlay, the 3D panel (robot model, lidar, costmaps, plan), and the HOC panel instead
of the generic service-call panel.
