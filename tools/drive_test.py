"""Step-response test of one robot: does the body really follow /<robot>/cmd_vel? Also measures the real-time factor.

Needs a Zenoh router and the Isaac app (pixi run tools/run_isaac.sh isaac/eval_app.py), then:

    pixi run python tools/drive_test.py --world w3_foothills_morning --robot husky

Drives a fixed list of (vx, wz) commands, teleporting back to the start before each one, and prints the measured
speeds. Nav2 can only steer well if "ratio" is close to 1 at every yaw rate, small ones included.
"""

from __future__ import annotations

import argparse
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from anytraverse_sim_eval.sim import SimClient
from anytraverse_sim_eval.world import Robot, World

STEPS = [(0.0, 0.1), (0.0, 0.2), (0.0, 0.4), (0.0, 0.8), (0.0, -0.4), (0.5, 0.0), (0.5, 0.1), (0.5, 0.3), (0.5, -0.6),
         (1.0, 0.3)]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--world", default="w3_foothills_morning")
    ap.add_argument("--robot", required=True)
    ap.add_argument("--start", default="s1")
    ap.add_argument("--seconds", type=float, default=5.0, help="sim seconds per command (the first 1.5 are ignored)")
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("drive_test")
    sim, world, robot = SimClient(node), World(a.world), Robot(a.robot)
    odom: list[tuple[float, ...]] = []
    joints: list[np.ndarray] = []

    def on_odom(m: Odometry) -> None:
        q, v = m.pose.pose.orientation, m.twist.twist
        tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q.x * q.x + q.y * q.y), -1, 1)))
        odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, v.linear.x, v.linear.y, v.angular.z, tilt))

    node.create_subscription(Odometry, "/odom", on_odom, qos_profile_sensor_data)
    node.create_subscription(JointState, f"/{robot.name}/joint_states",
                             lambda m: joints.append(np.abs(np.array(m.velocity))), qos_profile_sensor_data)
    pub = node.create_publisher(Twist, f"/{robot.name}/cmd_vel", 10)

    def drive(vx: float, wz: float, seconds: float) -> None:
        """Publish one command for `seconds` of sim time."""
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = vx, wz
        odom.clear()
        joints.clear()
        t_wall = time.time()
        while not odom or odom[-1][0] - odom[0][0] < seconds:
            pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.time() - t_wall > 120:
                raise SystemExit("no /odom for 120 s: is the simulation playing?")

    sim.wait_ready()
    start = world.point(a.start)
    sim.load_world(world)
    sim.spawn_robot(robot, world, start)
    sim.play()
    drive(0.0, 0.0, 5.0)
    print(f"{robot.name} in {a.world}\n   vx    wz |  vx real  wz real   ratio(wz)  max tilt  mean |joint vel|")
    sim_s = wall_s = 0.0
    for vx, wz in STEPS:
        sim.reset_robot(robot, world, start)
        drive(0.0, 0.0, 2.0)
        w0 = time.time()
        drive(vx, wz, a.seconds)
        wall_s += time.time() - w0
        o = np.array(odom)
        sim_s += o[-1, 0] - o[0, 0]
        o = o[o[:, 0] > o[0, 0] + 1.5]
        j = np.mean(joints[len(joints) // 3:], axis=0) if joints else np.zeros(1)
        ratio = f"{o[:, 3].mean() / wz:8.2f}" if wz else "       -"
        print(f"{vx:5.2f} {wz:5.2f} | {o[:, 1].mean():8.3f} {o[:, 3].mean():8.3f}   {ratio}   {o[:, 4].max():7.1f}   "
              f"{np.round(j, 2) if len(j) <= 4 else np.round(j.mean(), 2)}", flush=True)
    print(f"real-time factor {sim_s / wall_s:.2f}")
    pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
