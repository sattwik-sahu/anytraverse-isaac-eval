# How it works

```mermaid
flowchart LR
  subgraph host["Host (pixi)"]
    ORCH["pixi run eval<br/>experiment: laps, bag, record"]
    SES["pixi run spawn / sim<br/>session: robot + world"]
    STK["stack.py<br/>AnyTraverse extension"]
    ISAAC["Isaac Sim 6.2<br/>isaac/eval_app.py (headless)"]
    ZEN["rmw_zenohd :7447"]
    BAG["ros2 bag record"]
    HELP["robot_io.launch.py<br/>robot_state_publisher, map→odom, JPEGs"]
    MUX["twist_mux<br/>teleop > autonomy"]
  end
  subgraph docker["Docker (compose.sim.yaml)"]
    AT["AnyTraverse<br/>+ vel_gating"]
    NAV["Nav2<br/>MPPI + Smac + semantic layer"]
    FOX["Foxglove bridge :8765"]
  end
  SES -. "starts" .-> ISAAC & HELP
  STK -. "starts" .-> docker & MUX
  UI["Foxglove app<br/>HOC panel"]
  ISAAC -- "camera, lidar, odom, tf, clock" --> ZEN
  ZEN <--> AT & NAV & FOX & ORCH & BAG & HELP
  NAV -- "/cmd_vel" --> AT -- "/&lt;robot&gt;/cmd_vel_auto" --> MUX -- "/&lt;robot&gt;/cmd_vel" --> ISAAC
  FOX -- "/&lt;robot&gt;/cmd_vel_teleop" --> MUX
  AT -- "/trav_map" --> NAV
  FOX <--> UI
  UI -- "/human_call" --> AT
```

## Components

| Part | Runs | Role |
|---|---|---|
| Session (`anytraverse_sim_eval/session.py`) | host | Zenoh, Isaac Sim, world, robot and `robot_io.launch.py`: the robot's topics and Isaac's services. Kept open by `pixi run spawn` (bare) or `pixi run sim`, or opened by `pixi run eval` for one run |
| AnyTraverse stack (`stack.py`) | host | the extension on a session: docker compose (AnyTraverse, Nav2, Foxglove) and `anytraverse_support.launch.py` (twist_mux, map PNGs, bag throttle). On with `sim`; `eval` adds it to a `spawn` and takes it down after |
| Experiment (`experiment.py`, `populate_history.py`) | host | Nav2 goals, lap logic, teleports, costmap clears, bag, run record ([add your own](../tutorials/add-experiment.md)) |
| Isaac Sim app (`isaac/`) | host | world, robot, cameras, lidar, locomotion policies, `/eval/reset_robot` |
| Zenoh router | host | ROS 2 middleware (`rmw_zenoh_cpp`) for everything, host and containers |
| AnyTraverse | container | traversability from the camera + prompts, HOC requests, history, speed gating |
| Nav2 | container | global plan (Smac Hybrid-A*), local control (MPPI), costmaps with the semantic layer |
| `twist_mux` | host | the operator's teleop (priority 100) wins over AnyTraverse + Nav2 (10); autonomy returns 1 s after the last teleop command |
| Foxglove bridge | container | WebSocket for the Foxglove app; serves robot meshes |

## Frames

```text
map ──(static, = spawn pose)──▶ odom ──(Isaac, ground truth)──▶ base_link ─▶ camera_link ─▶ camera_optical_frame
                                                                          └▶ lidar_link
```

- `map` is the world frame. The static `map → odom` transform is the spawn pose, because Isaac's odometry starts at
  zero at the spawn point.
- Odometry is ground truth (no drift). Localization isn't part of the evaluation.
- The global costmap is static in `map` and covers the whole world. The local costmap rolls with the robot in `odom`.

## Between laps

1. Cancel the Nav2 goal; zero velocity.
2. `/eval/reset_robot`: teleport to the start, zero velocities; a legged policy restarts from its standing pose.
3. `clear_entirely` on both costmaps (now also clears the semantic layer, see [fixes](semantic-layer.md)).
4. AnyTraverse keeps running, so its scene history and preferences carry over to the next lap.

## Design

All decisions and their reasons are in the [PRD](../PRD.md).
