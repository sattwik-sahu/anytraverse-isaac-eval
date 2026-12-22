"""Slow copies of the image topics, for small bags: <topic>/compressed at 20 Hz -> /bag/<name>/compressed at a few Hz.

Started by anytraverse_support.launch.py. Messages are forwarded unchanged (original header stamp), so they still line up with
TF, odometry and /state. Foxglove keeps showing the full-rate topics.
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class BagThrottle(Node):
    def __init__(self) -> None:
        super().__init__("bag_throttle")
        self.period = 1.0 / self.declare_parameter("rate_hz", 2.0).value
        robot = self.declare_parameter("robot", "").value
        self.last: dict[str, float] = {}
        for name, topic in (("camera", f"/{robot}/camera/image_raw"), ("trav_map", "/trav_map"), ("unc_map", "/unc_map")):
            pub = self.create_publisher(CompressedImage, f"/bag/{name}/compressed", 5)
            self.create_subscription(CompressedImage, f"{topic}/compressed",
                                     lambda m, n=name, p=pub: self.forward(m, n, p), 5)

    def forward(self, msg: CompressedImage, name: str, pub) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if abs(t - self.last.get(name, -1e9)) >= self.period - 1e-3:
            self.last[name] = t
            pub.publish(msg)


def main() -> None:
    rclpy.init()
    try:
        rclpy.spin(BagThrottle())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
