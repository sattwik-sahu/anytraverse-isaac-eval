# Data format

* `data/bags/<run_id>/` (local only, gitignored): MCAP with zstd chunks. Topics are listed in
  `params/experiment.yaml` (`bag.topics`): compressed onboard + follow camera images, camera info, lidar, TF, odom,
  AnyTraverse `/trav_map`, `/unc_map`, `/state`, Nav2 plan/costmaps/cmd_vel, `/eval/events` (JSON lap events) and
  `/human_call/log` (every HOC prompt sent from the panel).
* `data/runs/<run_id>.json` (committed): user, robot, world, start/goal, init prompt, protocol, status
  (`completed`/`aborted`), and per lap: `result` (success/timeout/stuck/flipped/aborted), `sim_time_s`,
  `wall_time_s`, `path_length_m`, `final_goal_dist_m`, `hoc_requests` (rising edges of `hoc_req`), `human_calls`
  (prompts + sim time), `nav2_goal_retries`; bag size; git SHAs of every component.
* `data/index.json` (regenerated): one line per run and the list of evaluators.
* `<run_id>` = `<user-slug>__<world>__<robot>__<YYYYmmdd-HHMMSS>`.
* `data/logs/<run_id>/` (local): logs of every process of the run (Isaac, containers, bag, helpers).
