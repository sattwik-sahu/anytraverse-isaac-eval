"""Host-side helper nodes for one run (started by the orchestrator, never by hand).

* robot_state_publisher in /<robot>: robot_description (Foxglove 3D) + base_link -> sensor frames on /tf(_static)
* static map -> odom = the spawn pose (Isaac's odometry starts at zero at the spawn pose; map == world frame)
* raw -> JPEG republishers for the onboard and follow cameras, raw -> PNG (lossless) for AnyTraverse's
  /trav_map and /unc_map
* twist_mux: the operator's Foxglove Teleop (/<robot>/cmd_vel_teleop) wins over AnyTraverse + Nav2
  (/<robot>/cmd_vel_auto); the winner goes to the robot on /<robot>/cmd_vel
* bag_throttle: slow copies of those images under /bag/ (what the lite bag records)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    robot = LaunchConfiguration("robot").perform(context)
    urdf = open(LaunchConfiguration("urdf").perform(context)).read()
    x, y, z, yaw = (LaunchConfiguration(k).perform(context) for k in ("x", "y", "z", "yaw"))
    sim = {"use_sim_time": True}
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=robot,
             parameters=[{"robot_description": urdf, **sim}]),
        Node(package="tf2_ros", executable="static_transform_publisher", name="map_to_odom",
             arguments=["--x", x, "--y", y, "--z", z, "--yaw", yaw, "--frame-id", "map", "--child-frame-id", "odom"],
             parameters=[sim]),
    ]
    nodes.append(Node(
        package="twist_mux", executable="twist_mux", remappings=[("cmd_vel_out", f"/{robot}/cmd_vel")],
        parameters=[{"use_stamped": False, **sim,
                     # 1 s without a teleop message (button released) hands the robot back
                     "topics.teleop.topic": f"/{robot}/cmd_vel_teleop", "topics.teleop.timeout": 1.0,
                     "topics.teleop.priority": 100,
                     "topics.auto.topic": f"/{robot}/cmd_vel_auto", "topics.auto.timeout": 0.5,
                     "topics.auto.priority": 10}]))
    for cam in ("camera", "follow_cam"):
        topic = f"/{robot}/{cam}/image_raw"
        nodes.append(Node(
            package="image_transport", executable="republish", name=f"{cam}_jpeg",
            parameters=[{"in_transport": "raw", "out_transport": "compressed",
                         f"{topic}/compressed.jpeg_quality": 80}],
            remappings=[("in", topic), ("out/compressed", f"{topic}/compressed")]))
    for topic in ("/trav_map", "/unc_map"):
        nodes.append(Node(
            package="image_transport", executable="republish", name=f"{topic[1:]}_png",
            parameters=[{"in_transport": "raw", "out_transport": "compressed",
                         f"{topic}/compressed.format": "png", f"{topic}/compressed.png_level": 1}],
            remappings=[("in", topic), ("out/compressed", f"{topic}/compressed")]))
    nodes.append(Node(package="anytraverse_sim_eval", executable="bag_throttle",
                      parameters=[{"robot": robot, "rate_hz": float(LaunchConfiguration("bag_image_hz").perform(context))}]))
    return nodes


def generate_launch_description():
    args = [DeclareLaunchArgument(n) for n in ("robot", "urdf", "x", "y", "z", "yaw")]
    args.append(DeclareLaunchArgument("bag_image_hz", default_value="2.0"))
    return LaunchDescription([*args, OpaqueFunction(function=_nodes)])
