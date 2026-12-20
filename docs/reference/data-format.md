# Data format

## Names

```text
<run_id> = <user-slug>__<world>__<robot>__<YYYYmmdd-HHMMSS>
           ada-lovelace__w5_scrubland_windy__husky__20261212-101500
```

`<user-slug>` is `EVALUATOR_NAME` in lower case, with every other character run replaced by `-`.

## Files

| Path | In git | Content |
|---|---|---|
| `data/runs/<run_id>.json` | **yes** | the run record (below) |
| `data/index.json` | **yes** | one line per run plus the list of evaluators; regenerated after every run |
| `data/bags/<run_id>/` | no | rosbag2, MCAP storage, zstd chunks (`zstd_fast`), sim time |
| `data/logs/<run_id>/` | no | one log per process: `isaac.log`, `containers.log`, `rosbag.log`, … |

A simulation opened with `pixi run sim` logs to `data/logs/sim__<world>__<robot>__<time>/`.

## Run record

```json title="data/runs/<run_id>.json (abridged)"
{
  "run_id": "ada-lovelace__w5_scrubland_windy__husky__20261212-101500",
  "experiment": "populate_history",
  "user": {"name": "Ada Lovelace", "slug": "ada-lovelace"},
  "robot": "husky",
  "world": "w5_scrubland_windy",
  "start": {"name": "s1", "x": -42.0, "y": -42.0, "z": 1.04, "yaw": 0.785},
  "goal": {"name": "g1", "x": 44.0, "y": 42.0, "z": 0.07, "yaw": 0.0},
  "init_prompt": "ground: 1",
  "status": "completed",
  "error": null,
  "started_at": "2026-12-12T10:15:00+05:30",
  "finished_at": "2026-12-12T10:31:12+05:30",
  "protocol": {"laps": 2, "lap_timeout_s": 900, "...": "..."},
  "sim": {"physics_hz": 60, "render_hz": 20, "follow_cam_res": "640x480"},
  "laps": [
    {
      "index": 1, "result": "success",
      "sim_time_s": 212.4, "wall_time_s": 230.1,
      "path_length_m": 131.7, "final_goal_dist_m": 1.2,
      "hoc_requests": 3,
      "human_calls": [{"sim_time_s": 41.2, "prompt": "sand: 1; gravel: 1"}],
      "nav2_goal_retries": 0,
      "teleop_takeovers": 1, "teleop_time_s": 6.3
    }
  ],
  "bag": {"dir": "data/bags/<run_id>", "profile": "lite", "size_mb": 640.2},
  "versions": {"isaaclab_experiments": "<sha>", "anytraverse-ros-containerized": "<sha>",
               "anytraverse_ros": "<sha>", "semantic_segmentation_layer": "<sha>"}
}
```

| Field | Meaning |
|---|---|
| `experiment` | which experiment ran; runs made before it existed are all `populate_history` |
| `status` | `completed` (all laps ran) or `aborted` (++ctrl+c++ or an error, see `error`). Only `completed` turns the grid cell green. |
| `laps[].result` | `success`, `timeout`, `stuck`, `flipped` or `aborted` ([definitions](../tutorials/run-an-evaluation.md#4-laps)) |
| `laps[].sim_time_s` / `wall_time_s` | lap duration on the sim clock / the wall clock |
| `laps[].path_length_m` | distance driven (xy, from odometry) |
| `laps[].final_goal_dist_m` | distance to the goal when the lap ended |
| `laps[].hoc_requests` | rising edges of `hoc_req` in `/state`: how often AnyTraverse asked |
| `laps[].human_calls` | what the operator sent and when (sim time) |
| `laps[].nav2_goal_retries` | how often Nav2 rejected or aborted the goal and the orchestrator resent it |
| `laps[].teleop_takeovers` / `teleop_time_s` | how often and how long (sim time) the operator drove by hand |
| `bag.profile` | `lite` or `full` ([Record a video](../tutorials/full-bag.md)) |
| `versions` | git commit of every component, so a run can be reproduced |

## Bag topics

See [Experiment parameters → bag](../parameters/experiment.md#bag). `/eval/events` carries JSON strings
(`{"event": "lap_start", "sim_time_s": 12.3, …}`) for cutting the bag into laps.
