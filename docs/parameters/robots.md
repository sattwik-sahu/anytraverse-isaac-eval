# Robots: `tools/robots/specs.yaml`

Maintainer file. Each entry is turned into a robot package by
[the build steps](../tutorials/add-robot-or-world.md#a-wheeled-robot):
`assets/robots/share/anytraverse_sim_robots/<name>/{urdf/<name>.urdf, meshes/, usd/<name>_eval.usda, robot.json}`.

## `defaults`

Merged into every robot (a robot's own `camera:` / `lidar:` keys override single fields).

### `camera` (onboard, OAK-D Pro W optics)

| Key | Unit | Default | Meaning |
|---|---|---|---|
| `inset_m` | m | `0.05` | Camera x = front of the bounding box minus this. |
| `height_m` | m | `0.06` | Camera z = top of the bounding box plus this. |
| `pitch_deg` | deg | `10.0` | Tilt down. |
| `width`, `height` | px | `640`, `480` | Image size; AnyTraverse gets this image. |
| `hfov_deg` | deg | `95.0` | Horizontal field of view (OAK-D Pro W). Vertical follows from 4:3 → fx ≈ 293 px. |

Frames: `camera_link` (x forward) and `camera_optical_frame` (z forward, REP-103), both in the URDF and the TF tree.

### `lidar` (Ouster OS1-32, RTX model)

| Key | Unit | Default | Meaning |
|---|---|---|---|
| `x_m` | m | `0.0` | Lidar x in the base frame. |
| `mast_m` | m | `0.15` | Lidar z = top of the bounding box plus this. A visible mast (2 cm radius, no collision) fills the gap. Keep it low on small robots and dogs (0.05–0.08); the lidar only has to clear the body. |
| `config` | | `OS1` | Isaac RTX lidar config. |
| `variant` | | `OS1_REV6_32ch10hz1024res` | 32 channels, 10 Hz, 1024 columns. Published as `/<robot>/lidar/points`. |

## `robots.<name>`

| Key | Wheeled | Legged | Meaning |
|---|---|---|---|
| `kind` | `wheeled` | `legged` | Wheeled: differential-drive graph in the USD reads `/<name>/cmd_vel`. Legged: an RL policy in the Isaac app reads it. |
| `xacro` | one of | | `{package, includes: [...], macro}`: the xacro macro to expand (package installed in the pixi `robots` env). |
| `urdf` | one of | | `{file, package, package_dir, source}`: a URDF (or a `.xacro` file) checked out elsewhere (`--src-root`). |
| `usd` | | opt. | Isaac asset path of the robot (`/Isaac/Robots/...`). Without it the USD is imported from `urdf`. |
| `root_link` | | with `urdf` | Body link of the URDF; renamed to `base_link`. |
| `stand_height_m` | | with `urdf` | Spawn height of the body when standing. |
| `base_body` | | ✓ | Name of the body link in that USD (Go2 `base`). |
| `policy` | | ✓ | Locomotion policy key (see [policies](policies.md)). |
| `max_speed` | ✓ | ✓ | m/s. Wheeled: wheel speed limit in the drive graph. Legged: `cmd_vel` is clipped to it. |
| `camera`, `lidar` | opt. | opt. | Overrides of the defaults above. |
| `nav` | ✓ | ✓ | Nav2 limits, see below. |

### `nav`

Used by `pixi run gen-configs` for [Nav2](nav2.md).

| Key | Unit | Meaning |
|---|---|---|
| `vx_max` | m/s | Top forward speed (MPPI and velocity smoother). Reverse is fixed at 0.35 m/s. |
| `wz_max` | rad/s | Top turn rate. |
| `turning_radius` | m | Smac Hybrid-A* minimum turning radius. |

### Current robots

| Robot | kind | vx_max | wz_max | turning radius | max_speed |
|---|---|---|---|---|---|
| husky | wheeled | 0.8 | 1.5 | 0.5 | 1.0 |
| warthog | wheeled | 4.0 | 1.5 | 1.0 | 4.0 |
| scout_v2 | wheeled | 1.2 | 1.5 | 0.5 | 1.5 |
| go1 | legged | 1.0 | 1.0 | 0.3 | 1.0 |
| go2 | legged | 1.0 | 1.0 | 0.3 | 1.0 |

The wheeled robots may use 80 % of the manufacturer's top speed: [Husky A200](https://docs.clearpathrobotics.com/docs_robots/outdoor_robots/husky/a200/user_manual_husky)
1.0 m/s, [Warthog](https://docs.clearpathrobotics.com/docs_robots/outdoor_robots/warthog/user_manual_warthog) 18 km/h (5 m/s),
[Scout 2.0](https://docs.trossenrobotics.com/agilex_scout_20_docs/specifications.html) 1.5 m/s.

## `robot.json` (generated)

Written by `build_robot_usd.py`; read by the orchestrator and `gen-configs`. Don't edit by hand.

| Key | Meaning |
|---|---|
| `kind`, `policy` | from the spec |
| `z_low` | lowest point below the base frame (m, negative); used for the spawn height |
| `footprint` | Nav2 footprint polygon from the bounding box |
| `wheel_radius`, `track` | drive geometry (wheeled) |
| `camera`, `lidar` | final mount poses and settings |
