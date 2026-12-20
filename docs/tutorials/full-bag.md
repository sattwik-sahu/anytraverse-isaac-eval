# Record a video (full bag)

The default **lite** bag is small, so many long runs fit on one disk: a 248 s Husky lap took 106 MB (about 0.4 MB/s,
so roughly 0.4 GB for 15 minutes). It has TF, odometry, commands, the plan, the local costmap, AnyTraverse's state,
events and HOC logs at full rate, and the onboard camera and both AnyTraverse maps at 2 Hz.

`full` adds:

| Left out in `lite` | Why you might want it |
|---|---|
| onboard camera, follow camera, traversability and uncertainty maps at full rate | smooth video |
| `/<robot>/lidar/points` | point clouds in the 3D view, lidar-based analysis |
| `/global_costmap/costmap` | the whole-world costmap in a figure |

## One run with everything

```bash
pixi run eval -- --bag full
pixi run eval -- --bag full --robot go1 --world w3_foothills_morning
```

The flag holds until you quit the grid; each record stores its profile.

## Make it the default

```yaml title="params/experiment.yaml"
bag:
  profile: full
```

!!! warning "Disk"
    `full` writes about 7 MB/s, so a 15-minute lap is about 6 GB. Check free space before a long session.

## Add or remove topics

`bag.image_hz` sets the rate of the small image copies. `bag.topics` is always recorded, `bag.full_topics` only with `full` ([details](../parameters/experiment.md#bag)).

## Making the video

```bash
pixi run python tools/render_run_video.py data/bags/<run> --out data/videos/run.mp4
```

Needs a `full` bag. The tool replays the recorded poses in Isaac Sim and films the lap again in 1080p, then paints the
costmap (magenta) and the plan (cyan) on the real ground. Prompts are listed at the bottom, and every operator call gets a
card. Don't run it during an evaluation: it needs the GPU, up to an hour or more per lap and about 35 GB of free disk.

`--stills 20 95` renders only the pictures at 20 s and 95 s, in about a minute.
