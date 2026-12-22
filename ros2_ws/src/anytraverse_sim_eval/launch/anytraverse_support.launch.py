"""Host-side helpers of the AnyTraverse stack (started by stack.py, never by hand). The robot's own helpers are in
robot_io.launch.py.

* twist_mux: the operator's Foxglove Teleop (/<robot>/cmd_vel_teleop) wins over AnyTraverse + Nav2
  (/<robot>/cmd_vel_auto); the winner goes to the robot on /<robot>/cmd_vel
* raw -> PNG (lossless) for AnyTraverse's /trav_map and /unc_map
* bag_throttle: slow copies of the images under /bag/ (what the lite bag records)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    robot = LaunchConfiguration("robot").perform(context)
    sim = {"use_sim_time": True}
    nodes = [Node(
        package="twist_mux", executable="twist_mux", remappings=[("cmd_vel_out", f"/{robot}/cmd_vel")],
        parameters=[{"use_stamped": False, **sim,
                     # 1 s without a teleop message (button released) hands the robot back
                     "topics.teleop.topic": f"/{robot}/cmd_vel_teleop", "topics.teleop.timeout": 1.0,
                     "topics.teleop.priority": 100,
                     "topics.auto.topic": f"/{robot}/cmd_vel_auto", "topics.auto.timeout": 0.5,
                     "topics.auto.priority": 10}])]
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
    args = [DeclareLaunchArgument("robot"), DeclareLaunchArgument("bag_image_hz", default_value="2.0")]
    return LaunchDescription([*args, OpaqueFunction(function=_nodes)])
