# Quick start

Your first experiment: Scout 2.0 in w5 (rocky scrubland). Assumes [Setup](setup.md) is done, including `pixi run build`.

```bash
git lfs pull --include "assets/worlds/w5_scrubland_windy/**"    # 0.5 GB
pixi run eval -- --robot scout_v2 --world w5_scrubland_windy        # skips the grid
```

1. **Wait** 1–3 min while it brings everything up.
2. **Open Foxglove** when told: connect to `ws://localhost:8765`, import the printed layout, and (first time) drop
   the printed `.foxe` file on the window.
3. **Press Enter.** Recording starts; the robot drives 10 s later.
4. **Answer calls.** When the HOC panel turns red, type e.g. `sand: 1; gravel: 1` and **Send HOC**, or press **OK**.
   [More](../tutorials/hoc.md).
5. **Wait for both laps**, or ++ctrl+c++ to abort (clean shutdown either way).

![Follow camera, Scout 2.0 in w5](../assets/gifs/scout_v2_w5_follow_cam.gif){ width="640" }

You now have:

```text
data/bags/<you>__w5_scrubland_windy__scout_v2__<time>/   # the rosbag (stays on your machine)
data/runs/<you>__w5_scrubland_windy__scout_v2__<time>.json   # the record (commit this)
```

!!! success "Next"
    `pixi run eval` (no flags) for the full grid, then [send your results](../tutorials/send-results.md).
