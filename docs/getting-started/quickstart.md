# Quick start

Your first experiment: Scout 2.0 in w5 (rocky scrubland). Assumes [Setup](setup.md) is done.

```bash
git lfs pull --include "assets/worlds/w5_scrubland_windy/**"    # 0.5 GB
pixi run eval -- --robot scout_v2 --world w5_scrubland_windy        # skips the grid
```

1. **Wait for bring-up** (1–3 min). The terminal logs each step: Zenoh router → Isaac Sim (headless) → containers →
   world → robot → TF → Nav2 → first AnyTraverse map.
2. **Open Foxglove** when the terminal says so. Connect to `ws://localhost:8765`, import the printed layout file,
   and drop the printed `.foxe` file on the window the first time. You should see the camera images, the
   traversability map and the robot in 3D.
3. **Press Enter** in the terminal. Recording starts, and after `prestart_wait_s` (10 s) the robot drives.
4. **Answer the calls.** When the HOC panel turns red, AnyTraverse is asking. Type a preference such as
   `sand: 1; gravel: 1` and press **Send HOC**, or press **OK** to keep the current ones.
   See [Answer operator calls](../tutorials/hoc.md).
5. **Wait for both laps**, or press ++ctrl+c++ to abort. Everything is shut down cleanly either way.

![Follow camera, Scout 2.0 in w5](../assets/gifs/scout_v2_w5_follow_cam.gif){ width="640" }

You now have:

```text
data/bags/<you>__w5_scrubland_windy__scout_v2__<time>/   # the rosbag (stays on your machine)
data/runs/<you>__w5_scrubland_windy__scout_v2__<time>.json   # the record (commit this)
```

!!! success "Next"
    Run the grid without flags (`pixi run eval`) and work through your cells. Then
    [send your results](../tutorials/send-results.md).
