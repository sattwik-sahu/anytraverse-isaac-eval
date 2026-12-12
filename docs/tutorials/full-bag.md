# Record a video (full bag)

By default the bag uses the **lite** profile: cameras (JPEG), maps (PNG), TF, odometry, AnyTraverse state, the Nav2
plan and local costmap, events and HOC logs. It leaves out two big streams (the full profile measured ~7 MB/s; the lidar alone is ~2 MB/s raw):

| Left out in `lite` | Why you might want it |
|---|---|
| `/<robot>/lidar/points` | point clouds in the 3D view of a video, lidar-based analysis |
| `/global_costmap/costmap` | the whole-world costmap in a figure |

## One run with everything

```bash
pixi run eval -- --bag full
pixi run eval -- --bag full --robot spot --world w3_foothills_morning
```

The flag holds for the whole session (every cell you run until you quit the grid). The run record stores
which profile was used (`bag.profile`).

## Make it the default

```yaml title="params/experiment.yaml"
bag:
  profile: full
```

!!! warning "Disk"
    `full` writes about 7 MB/s, so a 15-minute lap is about 6 GB. Check free space before a long session.

## Add or remove topics

`bag.topics` is always recorded; `bag.full_topics` is added with `full`. `{robot}` is replaced by the robot's
name. See [Experiment parameters → bag](../parameters/experiment.md#bag).

## Making the video

Open the bag in Foxglove (*Open local file* → the `.mcap` in `data/bags/<run>/`), use the same layout, and screen
record. The follow camera (`/<robot>/follow_cam/image_raw/compressed`) is the best camera for video: it trails the
robot at a fixed distance with smoothing.
