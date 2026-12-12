# Record a video (full bag)

The default **lite** bag has cameras, maps, TF, odometry, AnyTraverse state, the plan, local costmap, events and
HOC logs. It leaves out two big streams:

| Left out in `lite` | Why you might want it |
|---|---|
| `/<robot>/lidar/points` | point clouds in the 3D view of a video, lidar-based analysis |
| `/global_costmap/costmap` | the whole-world costmap in a figure |

## One run with everything

```bash
pixi run eval -- --bag full
pixi run eval -- --bag full --robot spot --world w3_foothills_morning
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

`bag.topics` is always recorded, `bag.full_topics` only with `full` ([details](../parameters/experiment.md#bag)).

## Making the video

Open the `.mcap` from `data/bags/<run>/` in Foxglove with the same layout and screen-record. The follow camera
(`/<robot>/follow_cam/image_raw/compressed`) makes the best shots.
