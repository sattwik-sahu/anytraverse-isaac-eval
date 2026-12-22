# Use the simulation without AnyTraverse

`pixi run spawn` puts one robot in one world and keeps them running: the robot's topics and Isaac Sim's ROS 2 services,
**nothing else**. No AnyTraverse, no Nav2, no Foxglove bridge. Use it for your own navigation stack, teleop, data
collection, or anything else.

```bash
pixi run spawn -- --robot go1 --world w3_foothills_morning     # or without flags: choose in the grid
```

It is ready in about 20 s and prints the topics and services it has. ++ctrl+c++ stops it.

## Topics

`<robot>` is the robot's name (`husky`, `warthog`, `scout_v2`, `go1`, `go2`).

| Topic | Type | |
|---|---|---|
| `/<robot>/cmd_vel` | `geometry_msgs/Twist` | **drive the robot**: vx, wz (dogs also vy) |
| `/<robot>/camera/image_raw` (+ `/compressed`) | `sensor_msgs/Image` | onboard camera, 640×480 (OAK-D Pro W optics) |
| `/<robot>/camera/camera_info` | `sensor_msgs/CameraInfo` | |
| `/<robot>/lidar/points` | `sensor_msgs/PointCloud2` | Ouster OS1-32, 10 Hz |
| `/<robot>/follow_cam/image_raw` (+ `/compressed`) | `sensor_msgs/Image` | third-person camera behind the robot |
| `/<robot>/joint_states` | `sensor_msgs/JointState` | |
| `/<robot>/robot_description` | `std_msgs/String` | URDF |
| `/odom` | `nav_msgs/Odometry` | ground truth, zero at the spawn point |
| `/tf`, `/tf_static` | | `map → odom → base_link → sensors` ([frames](../reference/architecture.md#frames)) |
| `/clock` | | simulation time: use `use_sim_time: true` |

Legged robots stand still without commands; a command older than 0.5 s counts as zero.

## Services

Isaac Sim's [`simulation_interfaces`](https://github.com/ros-simulation/simulation_interfaces) services, for example:

| Service | |
|---|---|
| `/set_simulation_state` | play, pause, stop |
| `/step_simulation` | step while paused |
| `/get_entity_state`, `/get_entities` | where things are |
| `/spawn_entity`, `/delete_entity` | add or remove objects |
| `/load_world`, `/unload_world`, `/reset_simulation` | |
| `/eval/reset_robot` (`simulation_interfaces/srv/SetEntityState`) | teleport the robot (`/set_entity_state` cannot move an articulated robot) |

## Talk to it

Everything runs over **ROS 2 Jazzy with Zenoh** (`rmw_zenoh_cpp`, router on `localhost:7447`). In this repo:

```bash
pixi shell                                  # ROS 2 Jazzy, RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 topic list
ros2 topic pub -r 10 /husky/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
```

Your own Jazzy install works too: `export RMW_IMPLEMENTATION=rmw_zenoh_cpp`. Containers need `--network host`.

## And AnyTraverse?

`pixi run eval` works on an open `spawn` too: it adds AnyTraverse, Nav2 and Foxglove for the experiment and takes them
down again at the end, so you are back on the bare canvas. While they run, `/<robot>/cmd_vel` comes from `twist_mux`;
stop your own publishers on it during the experiment.

| Command | Robot + world | AnyTraverse, Nav2, Foxglove |
|---|---|---|
| `pixi run spawn` | kept open | no (an `eval` adds them while it runs) |
| `pixi run sim` | kept open | kept open |
| `pixi run eval` | joins the open one, or loads its own | always, for the experiment |
