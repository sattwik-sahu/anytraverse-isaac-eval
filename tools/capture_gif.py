"""Drive a robot open-loop in a world and save a camera GIF (docs / quick visual checks).

Needs the Isaac app running (pixi run tools/run_isaac.sh isaac/eval_app.py) and a Zenoh router:

    pixi run python tools/capture_gif.py --world w5_scrubland_windy --robot jackal --vx 1.0 --wz 0.1 --seconds 20

Loads the world, spawns the robot at --start, plays, waits --settle s, then publishes the constant command on
/<robot>/cmd_vel and saves every --every-th frame of /<robot>/<camera>/image_raw to docs/assets/gifs/ (or --out).
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from PIL import Image as PILImage
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from anytraverse_sim_eval.sim import SimClient
from anytraverse_sim_eval.world import Robot, World, repo_root


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--world", required=True)
    ap.add_argument("--robot", required=True)
    ap.add_argument("--start", default="s1")
    ap.add_argument("--camera", default="follow_cam", choices=["follow_cam", "camera"])
    ap.add_argument("--vx", type=float, default=1.0)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--settle", type=float, default=5.0, help="wall s after play before driving")
    ap.add_argument("--seconds", type=float, default=20.0, help="wall s of driving to record")
    ap.add_argument("--every", type=int, default=2, help="keep every n-th frame")
    ap.add_argument("--width", type=int, default=480)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("capture_gif")
    sim, world, robot = SimClient(node), World(a.world), Robot(a.robot)
    frames: list[PILImage.Image] = []
    stamps: list[float] = []
    recording = False
    n = 0

    def on_image(msg: Image) -> None:
        nonlocal n
        if not recording:
            return
        n += 1
        if n % a.every:
            return
        ch = 4 if msg.encoding in ("rgba8", "bgra8") else 3
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // ch, ch)[:, : msg.width, :3]
        if msg.encoding.startswith("bgr"):
            img = img[..., ::-1]
        im = PILImage.fromarray(np.ascontiguousarray(img))
        im.thumbnail((a.width, a.width))
        frames.append(im)
        stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    node.create_subscription(Image, f"/{robot.name}/{a.camera}/image_raw", on_image, qos_profile_sensor_data)
    pub = node.create_publisher(Twist, f"/{robot.name}/cmd_vel", 10)
    cmd = Twist()
    cmd.linear.x, cmd.linear.y, cmd.angular.z = a.vx, a.vy, a.wz

    sim.wait_ready()
    start = world.point(a.start)
    sim.load_world(world)
    sim.spawn_robot(robot, world, start)
    sim.play()
    t_end = time.time() + a.settle
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    recording = True
    t_end = time.time() + a.seconds
    while time.time() < t_end:
        pub.publish(cmd)
        rclpy.spin_once(node, timeout_sec=0.02)
    pub.publish(Twist())
    recording = False
    if len(frames) < 2:
        raise SystemExit(f"only {len(frames)} frames received on /{robot.name}/{a.camera}/image_raw")

    sim_s = stamps[-1] - stamps[0]
    ms = max(20, int(1000 * sim_s / (len(frames) - 1)))  # play back in sim time
    out = a.out or repo_root() / "docs" / "assets" / "gifs" / f"{robot.name}_{a.world.split('_')[0]}_{a.camera}.gif"
    out.parent.mkdir(parents=True, exist_ok=True)
    pal = [f.convert("P", palette=PILImage.Palette.ADAPTIVE, colors=128) for f in frames]
    pal[0].save(out, save_all=True, append_images=pal[1:], duration=ms, loop=0, optimize=True)
    print(f"[gif] {len(frames)} frames, {sim_s:.1f} sim s in {a.seconds:.0f} wall s (RTF {sim_s / a.seconds:.2f}) -> {out} "
          f"({out.stat().st_size / 1e6:.1f} MB)")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
