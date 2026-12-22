"""Host-side helpers every session needs: the robot's own topics (started by the session, never by hand).

* robot_state_publisher in /<robot>: robot_description + base_link -> sensor frames on /tf(_static)
* static map -> odom = the spawn pose (Isaac's odometry starts at zero at the spawn pose; map == world frame)
* raw -> JPEG republishers for the onboard and follow cameras (/<robot>/<camera>/image_raw/compressed)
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
    for cam in ("camera", "follow_cam"):
        topic = f"/{robot}/{cam}/image_raw"
        nodes.append(Node(
            package="image_transport", executable="republish", name=f"{cam}_jpeg",
            parameters=[{"in_transport": "raw", "out_transport": "compressed",
                         f"{topic}/compressed.jpeg_quality": 80}],
            remappings=[("in", topic), ("out/compressed", f"{topic}/compressed")]))
    return nodes


def generate_launch_description():
    args = [DeclareLaunchArgument(n) for n in ("robot", "urdf", "x", "y", "z", "yaw")]
    return LaunchDescription([*args, OpaqueFunction(function=_nodes)])
