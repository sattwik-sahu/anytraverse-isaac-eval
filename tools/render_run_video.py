"""1080p video of one recorded run: the follow camera with the costmap and the plan painted on the ground.

    pixi run python tools/render_run_video.py data/bags/<run> [--out run.mp4] [--stills 20 95] [--cache DIR]

Needs a `full` bag (`pixi run eval -- --bag full`): the lite bag has no follow camera. Don't run it during an eval.

1. Read the poses of the follow camera and of every robot link from the bag.
2. Replay them in Isaac Sim (tools/render_run_depth.py): a new 1080p picture, the depth of every pixel, a robot mask.
3. Put every pixel back into the world. Pixels close to the terrain, robot excluded, get the colour of the costmap
   cell (or the plan) they lie on. So the paint follows the hills and is hidden by whatever stands in front of it.

The chips at the bottom are AnyTraverse's prompts. A card shows every operator call: whether AnyTraverse asked for it
or the operator sent it unasked, and the new prompts.
"""

from __future__ import annotations

import argparse
import contextlib
import functools
import math
import multiprocessing
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message

from anytraverse_sim_eval.world import World, repo_root

W, H = 1920, 1080                       # tools/render_run_depth.py renders the same
F = 14.0 / 20.955 * W                   # follow camera optics, see isaac/eval_app.py
PLAN_WIDTH_M = 0.12
CARD_S, ASK_HOLD_S = 5.0, 1.0           # show an operator call this long; bridge flickering requests
RANGE_M = 15.0                          # paint up to this far from the camera
GROUND_M = 0.35                         # paint what is at most this high above the terrain (grass, small stones)
PLAN_CELL = 0.02                        # m, raster of the plan
CRF, WORKERS = 26, 12


def stamp(m) -> float:
    return m.sec + m.nanosec * 1e-9


def matrix(t) -> np.ndarray:
    """geometry_msgs/Transform -> 4x4."""
    x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                 [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                 [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = t.translation.x, t.translation.y, t.translation.z
    return m


def messages(bag: Path, topics: set[str]):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in topics}
    reader.set_filter(StorageFilter(topics=list(topics)))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        yield topic, deserialize_message(data, types[topic])


class Frames:
    """/tf and /tf_static of a bag: the pose of any frame in `map`, at the recorded sample nearest to a time."""

    def __init__(self, bag: Path) -> None:
        samples: dict[str, list] = {}
        self.parent: dict[str, str] = {}
        for _, m in messages(bag, {"/tf", "/tf_static"}):
            for t in m.transforms:
                self.parent[t.child_frame_id] = t.header.frame_id
                samples.setdefault(t.child_frame_id, []).append((stamp(t.header.stamp), matrix(t.transform)))
        self.times = {k: np.array([s[0] for s in v]) for k, v in samples.items()}
        self.mats = {k: [s[1] for s in v] for k, v in samples.items()}

    def pose(self, frame: str, t: float) -> np.ndarray:
        m = np.eye(4)
        while frame in self.parent:
            m = self.mats[frame][int(np.argmin(np.abs(self.times[frame] - t)))] @ m
            frame = self.parent[frame]
        return m


def ground(world: World, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """World.ground() for arrays."""
    hm, half, res = world._height
    fx, fy = (x + half) / res, (y + half) / res
    i = np.clip(np.floor(fx).astype(int), 0, hm.shape[1] - 2)
    j = np.clip(np.floor(fy).astype(int), 0, hm.shape[0] - 2)
    ax, ay = fx - i, fy - j
    return ((hm[j, i] * (1 - ax) + hm[j, i + 1] * ax) * (1 - ay)
            + (hm[j + 1, i] * (1 - ax) + hm[j + 1, i + 1] * ax) * ay)


def level(links: np.ndarray, names: list[str], world: World) -> np.ndarray:
    """Put the robot back on the ground: the odometry frame can be tilted by a fraction of a degree, which adds up to
    0.2 m of height over a lap. Fits that tilt to the feet or wheels and the terrain, and takes it out of every link."""
    contact = links[:, [k for k, n in enumerate(names) if "foot" in n or "wheel" in n]][:, :, :3, 3]
    height = (contact[..., 2] - ground(world, contact[..., 0], contact[..., 1])).min(1)
    xy = links[:, names.index("base_link"), :2, 3] - links[0, names.index("base_link"), :2, 3]
    a, keep = np.c_[np.ones(len(xy)), xy], np.ones(len(xy), bool)
    for _ in range(6):                                                         # ignore jumps, bumps and falls
        fit = np.linalg.lstsq(a[keep], height[keep], rcond=None)[0]
        error = np.abs(height - a @ fit)
        keep = error <= 3 * np.median(error) + 1e-6
    out = links.copy()
    out[:, :, 2, 3] -= (xy @ fit[1:])[:, None]
    print(f"robot height corrected by up to {np.abs(xy @ fit[1:]).max():.2f} m")
    return out


def costmap_palette() -> np.ndarray:
    """The "costmap" colours of RViz and Foxglove (BGR) for occupancy 0..100."""
    v = 255 * np.arange(101) // 100
    pal = np.stack([255 - v, np.zeros(101, int), v], 1)
    pal[99], pal[100] = (255, 255, 0), (255, 0, 255)
    return pal.astype(np.float32)


def film_palette() -> tuple[np.ndarray, np.ndarray]:
    """Colour (BGR) and opacity for occupancy 0..100: faint violet far from an obstacle, magenta on it.

    No forest, soil, water or snow has these colours."""
    stops = [0, 30, 70, 99, 100]
    bgr = np.array([[255, 120, 190], [255, 80, 180], [250, 40, 200], [200, 0, 255], [200, 0, 255]], float)
    x = np.arange(101)
    return (np.stack([np.interp(x, stops, bgr[:, k]) for k in range(3)], 1).astype(np.float32),
            np.interp(x, stops, [0.0, 0.07, 0.15, 0.27, 0.27]).astype(np.float32))


def grade(img: np.ndarray) -> np.ndarray:
    """Film look: clear mid-tones, cool shadows, warm highlights, soft vignette. BGR float 0..255 in and out."""
    x = img / 255.0
    x = x + 0.55 * (x - cv2.GaussianBlur(x, (0, 0), 1.2))                      # crisp detail
    x = np.clip(x, 0, 1) ** 0.86                                               # open the shadows under the trees
    x = x + 0.16 * (x * x * (3 - 2 * x) - x) * 2                               # S-curve
    lum = (x @ np.array([0.0722, 0.7152, 0.2126], np.float32))[..., None]
    x = lum + (x - lum) * 1.12
    x = x + np.clip(1 - lum * 2, 0, 1) * np.array([0.035, 0.012, -0.018]) + np.clip(lum * 2 - 1, 0, 1) * np.array(
        [-0.045, 0.012, 0.04])
    yy, xx = np.mgrid[0:H, 0:W]
    r = np.hypot((xx - W / 2) / (W / 2), (yy - H / 2) / (H / 1.7))
    return (np.clip(x * (1 - 0.32 * np.clip(r - 0.6, 0, 1) ** 1.5)[..., None], 0, 1) * 255).astype(np.float32)


@functools.lru_cache
def font(size: int, weight: str = "SemiBold") -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(f"/usr/share/fonts/opentype/inter/Inter-{weight}.otf", size)


GOOD, BAD, ASK = (124, 226, 160), (255, 128, 112), (255, 92, 80)


def draw_text(img: np.ndarray, t: float, calls: list[Call], asks: np.ndarray) -> np.ndarray:
    """The prompts as chips along the bottom and a card for every operator call."""
    base = Image.fromarray(cv2.cvtColor(img.astype(np.uint8), cv2.COLOR_BGR2RGB)).convert("RGBA")
    top = Image.new("RGBA", base.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(top)

    def chips(items: list[tuple[str, float]], x: int, y: int, size: int, fade: float = 1.0) -> int:
        f = font(size)
        for name, value in items:
            label, color = f"{name}  {value:+g}", GOOD if value > 0 else BAD
            w = int(d.textlength(label, f)) + int(size * 2.3)
            h = int(size * 1.75)
            d.rounded_rectangle((x, y, x + w, y + h), h // 2, (12, 16, 20, int(165 * fade)),
                                (*color, int(170 * fade)), 2)
            d.ellipse((x + size * .6, y + h / 2 - size * .2, x + size, y + h / 2 + size * .2), (*color, int(255 * fade)))
            d.text((x + size * 1.35, y + h / 2), label, (255, 255, 255, int(255 * fade)), f, anchor="lm")
            x += w + size // 2
        return x

    known = [p for c in calls if c.time <= t for p in c.prompts]
    d.text((48, H - 102), "PROMPTS", (255, 255, 255, 190), font(17, "Bold"), anchor="lm")
    chips(known, 48, H - 84, 22)

    asking = bool(np.any((asks <= t) & (asks > t - ASK_HOLD_S)))
    call = next((c for c in reversed(calls[1:]) if c.time <= t < c.time + CARD_S), None)
    if call:
        fade = min(1.0, (t - call.time) / 0.25, (call.time + CARD_S - t) / 0.4)
        sub = "AnyTraverse asked for help" if call.asked else "Sent early by the operator"
        size = 34
        need = sum(int(d.textlength(f"{n}  {v:+g}", font(size))) + int(size * 2.3) + size // 2 for n, v in call.prompts)
        x0, y0, w = 48, 48, max(560, need + 48)
        d.rounded_rectangle((x0, y0, x0 + w, y0 + 190), 22, (10, 14, 18, int(185 * fade)))
        d.rounded_rectangle((x0, y0, x0 + 8, y0 + 190), 4, (*ASK, int(255 * fade)))
        d.text((x0 + 32, y0 + 38), "OPERATOR CALL", (*ASK, int(255 * fade)), font(26, "Bold"), anchor="lm")
        d.text((x0 + 32, y0 + 74), sub, (225, 230, 235, int(230 * fade)), font(22, "Medium"), anchor="lm")
        chips(call.prompts, x0 + 32, y0 + 106, size, fade)
    elif asking:
        d.rounded_rectangle((48, 48, 560, 148), 22, (10, 14, 18, 185))
        d.rounded_rectangle((48, 48, 56, 148), 4, (*ASK, 255))
        d.text((80, 84), "OPERATOR CALL", (*ASK, 255), font(26, "Bold"), anchor="lm")
        d.text((80, 118), "AnyTraverse asks for help ...", (225, 230, 235, 230), font(22, "Medium"), anchor="lm")
    return cv2.cvtColor(np.asarray(Image.alpha_composite(base, top).convert("RGB")), cv2.COLOR_RGB2BGR)


@dataclass
class Call:
    """Prompts that appeared in AnyTraverse's preferences at one moment (the first Call: the initial prompt)."""

    time: float
    prompts: list[tuple[str, float]]
    asked: bool                         # AnyTraverse was waiting for an operator just before


def read_calls(bag: Path) -> tuple[list[Call], np.ndarray]:
    """Every operator call of a bag, and the times at which AnyTraverse was waiting for one."""
    calls, asks, known, t = [], [], {}, 0.0
    for _, m in messages(bag, {"/state"}):
        t = stamp(m.header.stamp)
        now = {p.prompt: round(p.trav, 2) for p in m.trav_prefs}
        new = [(k, v) for k, v in now.items() if known.get(k) != v]
        if new:
            calls.append(Call(t if calls else -math.inf, new, bool(asks) and t - asks[-1] < 5.0))
        known = now
        if m.status.hoc_req:
            asks.append(t)
    return calls, np.array(asks)


def paint(n: int) -> bytes:
    """One finished frame (runs in a worker process; everything it needs is in JOB)."""
    cv2.setNumThreads(1)
    j = JOB
    img = grade(cv2.imread(str(j["dir"] / "rgb" / f"{n:05d}.jpg")).astype(np.float32))
    z, cam = j["depth"][n].astype(np.float32), j["cams"][n]
    u, v = np.meshgrid((np.arange(W) + 0.5 - W / 2) / F, (np.arange(H) + 0.5 - H / 2) / F)
    p = (np.stack([u, v, np.ones_like(u)], -1) * z[..., None]) @ cam[:3, :3].T + cam[:3, 3]
    above = p[..., 2] - ground(j["world"], p[..., 0], p[..., 1])
    on = (z > 0.1) & (z < RANGE_M) & (j["mask"][n] == 0) & (np.abs(above) < GROUND_M)
    far = np.clip((RANGE_M - z) / 4.0, 0, 1)                                   # fade out instead of a hard border
    cost, plan = j["cost"][n], j["plan"][n]
    if cost is not None:
        grid, (ox, oy), res = cost
        m2o = j["map_to_odom"]
        q = (p[..., :2] - m2o[:2, 3]) @ m2o[:2, :2]                            # map -> odom
        c = cv2.remap(grid, ((q[..., 0] - ox) / res - 0.5).astype(np.float32),
                      ((q[..., 1] - oy) / res - 0.5).astype(np.float32), cv2.INTER_LINEAR, borderValue=0)
        colors, alphas = film_palette()
        k = np.clip(c, 0, 100).astype(int)
        al = (alphas[k] * on * far)[..., None]
        img = img * (1 - al) + colors[k] * al
        edge = np.clip(1 - np.abs(c - 97.0) / 2.5, 0, 1) * on * far * 0.35       # thin outline of what is blocked
        img = img * (1 - edge[..., None]) + np.array([240, 150, 255], np.float32) * edge[..., None]
    if plan is not None and len(plan) > 1:
        corner, side = cam[:2, 3] - RANGE_M, int(2 * RANGE_M / PLAN_CELL)
        line = np.zeros((side, side), np.uint8)
        cv2.polylines(line, [((plan - corner) / PLAN_CELL).astype(np.int32)], False, 255, 1)
        dist = cv2.distanceTransform(255 - line, cv2.DIST_L2, 5) * PLAN_CELL
        d = cv2.remap(dist, ((p[..., 0] - corner[0]) / PLAN_CELL).astype(np.float32),
                      ((p[..., 1] - corner[1]) / PLAN_CELL).astype(np.float32), cv2.INTER_LINEAR, borderValue=9)
        half = PLAN_WIDTH_M / 2
        core = np.clip((half - d) / 0.015 + 0.5, 0, 1) * on * far * 0.8
        glow = np.exp(-np.clip(d - half, 0, None) / 0.07) * on * far * 0.35
        img = img + np.array([100, 80, 10], np.float32) * glow[..., None]
        img = img * (1 - core[..., None]) + np.array([255, 245, 120], np.float32) * core[..., None]
    return draw_text(np.clip(img, 0, 255), j["times"][n], j["calls"], j["asks"]).tobytes()


JOB: dict = {}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--cache", type=Path, help="keep the replay here (~25 GB for 3 min) and reuse it")
    ap.add_argument("--stills", type=float, nargs="+", metavar="S", help="only these moments (s), as <out>_<s>.jpg")
    a = ap.parse_args()
    bag = a.bag.resolve()
    _, world_name, robot, _ = bag.name.split("__")
    out = a.out or bag.with_suffix(".mp4")
    image_topic = f"/{robot}/follow_cam/camera_info"

    frames = Frames(bag)
    if "follow_cam" not in frames.parent:
        raise SystemExit("no follow camera pose in this bag: record with `pixi run eval -- --bag full`")
    # what the robot knew at every follow camera frame
    times, costs, plans, cost, plan = [], [], [], None, None
    for topic, m in messages(bag, {image_topic, "/plan", "/local_costmap/costmap"}):
        if topic == "/plan":
            plan = np.array([[s.pose.position.x, s.pose.position.y] for s in m.poses])
        elif topic == "/local_costmap/costmap":
            cost = (np.clip(np.array(m.data, np.int16), 0, 100).reshape(m.info.height, m.info.width).astype(np.float32),
                    (m.info.origin.position.x, m.info.origin.position.y), m.info.resolution)
        elif not times or stamp(m.header.stamp) > times[-1]:
            times.append(stamp(m.header.stamp))
            costs.append(cost)
            plans.append(plan)
    times = np.array(times)
    links = [k for k in frames.parent if k not in ("odom", "follow_cam")]
    cams = np.stack([frames.pose("follow_cam", t) for t in times])
    poses = level(np.stack([[frames.pose(k, t) for k in links] for t in times]), links, World(world_name))
    if a.stills:
        pick = [int(np.argmin(np.abs(times - times[0] - s))) for s in a.stills]
        times, cams, poses = times[pick], cams[pick], poses[pick]
        costs, plans = [costs[k] for k in pick], [plans[k] for k in pick]
    calls, asks = read_calls(bag)
    if a.cache:
        a.cache.mkdir(parents=True, exist_ok=True)
    with contextlib.nullcontext(a.cache) if a.cache else tempfile.TemporaryDirectory(dir=bag.parent) as tmp:
        tmp = Path(tmp)
        np.savez(tmp / "poses.npz", cams=cams, names=np.array(links),
                 links=poses)
        if not (tmp / "robot.npy").exists():
            with (tmp / "isaac.log").open("w") as f:
                subprocess.run([str(repo_root() / "tools" / "run_isaac.sh"),
                                str(repo_root() / "tools" / "render_run_depth.py"), "--world", world_name, "--robot", robot,
                                "--poses", str(tmp / "poses.npz")], stdout=f, stderr=subprocess.STDOUT)
        if not (tmp / "robot.npy").exists():
            raise SystemExit("replay failed:\n" + "\n".join((tmp / "isaac.log").read_text().splitlines()[-30:]))
        JOB.update(dir=tmp, depth=np.load(tmp / "depth.npy", mmap_mode="r"), mask=np.load(tmp / "robot.npy", mmap_mode="r"),
                   cams=cams, world=World(world_name), cost=costs, plan=plans, map_to_odom=frames.pose("odom", times[0]),
                   times=times, calls=calls, asks=asks)
        with multiprocessing.get_context("fork").Pool(WORKERS) as pool:
            done = pool.imap(paint, range(len(times)), chunksize=4)
            if a.stills:
                for s, data in zip(a.stills, done):
                    cv2.imwrite(f"{out.with_suffix('')}_{s:g}.jpg", np.frombuffer(data, np.uint8).reshape(H, W, 3))
                return
            ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s",
                                   f"{W}x{H}", "-r", "20", "-i", "-", "-c:v", "libx264", "-preset", "slow", "-crf", str(CRF),
                                   "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)], stdin=subprocess.PIPE)
            for data in done:
                ff.stdin.write(data)
            ff.stdin.close()
            if ff.wait():
                raise SystemExit("ffmpeg failed")
    print(f"{len(times)} frames -> {out} ({out.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
