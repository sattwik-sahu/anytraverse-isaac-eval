# Isaac Sim app: `isaac/eval_app.py`

The headless Isaac Sim 6.2 app. `pixi run sim` / `eval` start it through `tools/run_isaac.sh` with values from
[`sim:`](experiment.md#sim) and then drives it over ROS 2. You only start it by hand for debugging.

```bash
pixi run tools/run_isaac.sh isaac/eval_app.py [--physics-hz 60] [--render-hz 20] [--follow-res 640x480] \
    [--follow-distance 2.0] [--gui]
```

## Flags

| Flag | Default | From | Meaning |
|---|---|---|---|
| `--physics-hz` | `60` | `sim.physics_hz` | Physics rate. A legged robot replaces it with its policy's rate when it spawns. |
| `--render-hz` | `20` | `sim.render_hz` | App frame rate: rendering, camera publishing and ROS graphs. The app never runs faster than real time. |
| `--follow-res` | `640x480` | `sim.follow_cam_res` | Follow camera resolution. |
| `--follow-distance` | `2.0` | (fixed) | Follow camera distance behind the robot in m, plus 1.5 × the robot's size. |
| `--gui` | off | | Opens the Isaac Sim window (debugging only; slower). |

!!! info "How rates work"
    Each app frame renders once and steps physics `physics_hz / render_hz` times. With 60/20, three physics
    steps per camera frame. The real-time factor depends on render cost, so `render_hz` is the main speed knob.

## Services and topics it provides

| Name | Type | What |
|---|---|---|
| `/load_world`, `/spawn_entities`, `/set_simulation_state`, … | `simulation_interfaces` | from Isaac's `isaacsim.ros2.sim_control` extension |
| `/eval/reset_robot` | `simulation_interfaces/srv/SetEntityState` | teleports a robot with zero velocity (`/set_entity_state` can't move articulations) |
| `/clock` | `rosgraph_msgs/Clock` | sim time |
| `/odom`, `/tf` | | ground-truth odometry, `odom → base_link` |
| `/<robot>/camera/{image_raw,camera_info}` | | onboard camera, `render_hz` |
| `/<robot>/follow_cam/{image_raw,camera_info}` | | chase camera, smoothed, `render_hz` |
| `/<robot>/lidar/points` | `PointCloud2` | OS1-32, 10 Hz |
| `/<robot>/joint_states` | | joint angles |
| `/<robot>/cmd_vel` (sub) | `Twist` | wheeled: drive graph; legged: policy (0.5 s timeout → stand) |

## Render settings

Fixed in `RENDER_SETTINGS`, chosen for speed. Real-time ray-traced lighting with shadows. Reflections,
translucency, ambient occlusion, indirect diffuse, motion blur, depth of field, bloom and lens flares are off. DLSS
runs in performance mode, and the texture streaming budget is 40 %.

!!! note "Crash reports"
    `/crashreporter/enabled` is off so that crash dumps aren't uploaded. If Isaac crashes, its log in
    `data/logs/<run>/isaac.log` has the details.
