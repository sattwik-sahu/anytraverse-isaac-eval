# PRD — AnyTraverse Isaac Sim evaluation pipeline

!!! info "How to read this"
    The first sections are the original plan. Where a later *Changes* section says something else, the latest one wins.

## Context
Goal: a repeatable, shareable sim evaluation of AnyTraverse (VLM traversability + human operator call (HOC) + scene
history) on 6 pre-built offroad worlds × 5 robots (see Changes 2026-12-12b). A friend clones the repo, picks a robot×world cell in a TUI, and
the pipeline runs headless Isaac Sim 6.2 plus the containerized AnyTraverse/Nav2 stack. They monitor and send HOCs from
Foxglove and get a named rosbag plus metadata. One experiment = N laps (default 2) of start→goal, teleporting back
between laps. AnyTraverse history is kept and costmaps are cleared, which isolates how much history cuts HOCs.

A living PRD goes in the repo at `docs/PRD.md`. It holds the decisions below and gets updated as things change.

## Decisions locked (from Q&A)
| Topic | Decision |
|---|---|
| LFS | GitHub LFS. `.lfsconfig` sets `fetchexclude=assets/worlds/**`, and `pixi run fetch-worlds w1 w3` pulls only the worlds you need |
| Containers repo | Git submodule `external/anytraverse-ros-containerized`, new branch `sim/isaac-eval` off `robots/tamu-warthog`. Semantic-layer fix goes on a fork branch you control |
| Isaac Sim | Runs on the host from `~/isaacsim` (6.2.0), started via `isaacsim_bringup` in Pixi, rmw_zenoh. Everything else runs in docker compose |
| Protocol | `laps` (default 2) and per-lap `timeout_s` in params. On timeout, stuck or flip: lap marked failed, robot teleported to start, next lap runs. Bag keeps recording |
| Quadrupeds | **Spot**: bundled flat policy. **Go2**: Isaac Lab rough checkpoint, actor MLP rebuilt from the checkpoint, PhysX-raycast height scan |
| Spawn/goal | One pair per world in params (default `s1→g1`). Grid = robot × world (36 cells) |
| Data | Per-run `data/runs/<run>.json` committed to git. `data/index.json` is regenerated and holds the users list. Bags go to gitignored `data/bags/`. **Grid completion is per evaluator** |
| Frames | Ground-truth odom. map≡world (static map→odom). Global costmap static 130×130 m in `map`. Local costmap rolling 20×20 m in `odom`. Teleport + clear both costmaps between laps |
| Topics | `/<robot>/…` for robot I/O (camera, lidar, cmd_vel, joint_states, robot_description). `/odom`, `/tf` and `/clock` are global. AnyTraverse and Nav2 topics are global |
| Init prompt | Global `init_prompt` plus optional per-world override in params, recorded in metadata |
| Bag | Curated topics, mcap + zstd, compressed images, `/human_call` service events, `/eval/events` |

## Amendments (user, post-approval)
- **ONE command**: `pixi run eval` does everything. First run: name prompt, docker image build/pull if missing,
  HF weights seeding into the `hf-cache` volume if empty, robot description build. Then TUI → compose up →
  Isaac → laps → bag/metadata → teardown. No manual launchers. Ctrl+C anywhere = clean teardown.
- **Images 640×480** (onboard + follow cam). OAK-D Pro W FOV kept (95° H → fx≈293 px; VFOV from 4:3 aspect).
- **FPS optimisation** (measured in spike, knobs in params): RTX real-time `RaytracedLighting` mode, DLSS perf,
  disable reflections/translucency/AO/indirect diffuse/motion blur/DOF, low texture streaming budget, no viewport
  window (headless), physics 60 Hz with rendering decimated (`rendering_dt` 1/15–1/20) so cameras render only when
  published, camera/lidar publish rates via frameSkip, CPU physics vs GPU compared, `/app/asyncRendering`,
  lidar 10 Hz. Report achieved RTF/FPS per world.
- **Bags never pushed** (gitignored; you collect from evaluators). Only `data/runs/*.json` + `data/index.json` in git.

## Repo layout (new repo, `git init` + `git lfs install`)
```
CLAUDE.md                      # karpathy skills (curl'd verbatim) + project rules appended
README.md  docs/ + zensical.toml   # docs site (Zensical) → GitHub Pages by .github/workflows/docs.yml
.gitattributes .lfsconfig .gitignore .env (gitignored: EVALUATOR_NAME)
pixi.toml                      # host env: ros-jazzy-ros-base, rmw-zenoh-cpp, simulation-interfaces, nav2-msgs,
                               #   anytraverse_msgs (built), textual (TUI), colcon; tasks: build, eval, fetch-worlds, build-robots…
params/experiment.yaml         # robots[], worlds{name: {pair, init_prompt?}}, laps, timeout_s, prestart_wait_s,
                               #   goal_tolerance_m, stuck/flip thresholds, init_prompt, bag topics, sim render rates
assets/worlds/<w>/<w>.usdz + nav/{experiments.yaml,occupancy.*,heightmap.npy,metadata.json}   [LFS]
assets/robots/<robot>/{<robot>.urdf, <robot>_eval.usda, payloads/}  [LFS]; assets/policies/{spot,go2}/  [LFS]
external/anytraverse-ros-containerized   (submodule, sim/isaac-eval)
external/isaacsim_ros2_ws                (submodule: your fork, for isaacsim_bringup only; colcon base-path into it)
isaac/                         # code that runs INSIDE Isaac Sim's python
  eval_app.py                  #   standalone headless app: enables ros2.bridge + ros2.sim_control, steps sim
  follow_camera.py             #   smoothed chase cam prim + ROS2 camera publisher
  quadruped_controller.py      #   cmd_vel → policy (spot flat / go2 rough), height_scan.py (187 PhysX raycasts)
  robot_reset_service.py       #   fallback /eval/reset_robot if sim_control SetEntityState misbehaves on articulations
tools/build_robot.py           # URDF→USD import + sensors + ROS2 OmniGraphs (adapted from offroad-isaac-worlds robot_ros2_setup.py)
ros2_ws/src/anytraverse_sim_eval/   # orchestrator node, TUI, metadata/bag helpers (python, pytest)
foxglove/hoc-panel/            # TS extension source (create-foxglove-extension) + built .foxe
docker/compose.sim.yaml        # includes submodule compose; overrides for sim (use_sim_time, CONFIG_DIR, recorder, rsp, foxglove)
data/runs/*.json  data/index.json  data/bags/ (gitignored)
```

## Reuse (no reinvention)
- **Worlds and spawn data**: copy `/mnt/toshiba_hdd/simulations/assets/scenes/offroad/worlds/<w>/{<w>.usdz, nav/}`. Spawn z comes from `nav/heightmap.npy`, using the same sampling as `tools/spawn_sim.py::ground()`.
- **Robot USD + ROS graphs**: `offroad-isaac-worlds/tools/robot_ros2_setup.py`, which already builds cmd_vel→diff-drive, odom + TF, joint states, IMU, camera and OS1 RTX lidar graphs. Changes I'll make:
  - camera set to OAK-D Pro W specs
  - proper `camera_optical_frame` TF
  - namespace set to the robot name
  - odom pinned to the world frame
- **Existing robot files**: `robots/{jackal,warthog,husky}` (urdf/xacro + jackal/warthog USDs).
- **URDF sources**:
  - Clearpath: `ros-jazzy-clearpath-platform-description` (a200 Husky, j100 Jackal, w200 Warthog)
  - Scout Mini: `agilexrobotics/ugv_gazebo_sim` (`scout_mini.xacro` + meshes)
  - Spot: `/Isaac/Robots/BostonDynamics/spot/spot.usd` and bundled `Spot_Policies/physx_policy.pt`
  - Go2: `/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd` and the Isaac Lab `Isaac-Velocity-Rough-UnitreeGo2` rsl_rl checkpoint
- **Sim control**: `isaacsim.ros2.sim_control` services (`/load_world`, `/spawn_entities`, `/set_entity_state`, `/set_simulation_state`, `/get_entity_state`, `/reset_simulation`), `simulation_interfaces` msgs.
- **ROS stack**: `anytraverse-ros-containerized` compose (zenohd, anytraverse with `hf-cache` volume for model weights, navigation, foxglove). The AnyTraverse config is copied unchanged from `config/warthog`.
- **Sensors**: RTX lidar `OS1_REV6_32ch10hz1024res`. Camera: OAK-D Pro W RGB optics (IMX378, ~95° H × 72° V, pinhole, resolution configurable, tilt 10° down). The Isaac `OAK-D_Pro_W_PoE` asset is used for the mesh if useful.

## Semantic segmentation layer: findings so far (report + fix on fork branch)
1. **Costmap clear does not clear it** (confirmed in code). `SemanticSegmentationLayer::reset()` (`src/semantic_segmentation_layer.cpp:653`) only resets the grid. The `SegmentationBuffer` temporal tile map survives, so cells get redrawn on the next `updateBounds`. That breaks the clear-between-laps requirement. Fix: `reset()` also clears every buffer's tile map.
2. **Suspected cause of "projected twice"** (strong suspect). With `camera_optical_frame: ""` (as in the warthog config), `bufferProjectedSegmentation` transforms points into the CameraInfo `frame_id` and then applies `opticalFromPhysical()` (`segmentation_buffer.cpp:426-486`). If that frame is already a REP-103 optical frame (Isaac, Ouster/most drivers), the axis swap happens twice and points land on the wrong pixels. Fix:
   - require or auto-detect an optical frame
   - add a gtest using fake inputs
   - set `camera_optical_frame` explicitly in all configs
   I'll also check for literal duplicate marking (the local and global costmaps each running the layer is expected; anything else gets reported).

## Runtime flow (`pixi run eval`)
1. **Evaluator name**: if `.env` has no `EVALUATOR_NAME`, ask for it in the CLI and write it to `.env`.
2. **Grid**: the Textual TUI shows robots × worlds. Cells this user completed show a green filled box; the rest show an empty box. Click a cell → confirm line below it → `y`.
3. **ROS stack**: `docker compose -f docker/compose.sim.yaml up -d`, with `CONFIG_DIR=…/config/sim/<robot>` and `use_sim_time`. This brings up zenohd, anytraverse, nav2, foxglove_bridge and robot_state_publisher (`/<robot>/robot_description`).
4. **Isaac Sim**: `ros2 launch isaacsim_bringup run_isaacsim.launch.xml standalone:=isaac/eval_app.py` (headless). Then wait for the sim_control services.
5. **Load world and spawn**: `/load_world` with the world usdz, then `/spawn_entities` with the robot USD at the spawn pose. The app attaches the follow cam and the quadruped controller when needed. Then `/set_simulation_state` PLAYING.
6. **Foxglove**: print the instructions (app.foxglove.dev or the desktop app, `ws://localhost:8765`), the absolute path of `…/config/sim/<robot>/anytraverse_<robot>.json`, and the `.foxe` path. Wait for Enter.
7. **Recording**: start the recorder container, writing into a staging volume. Bag name: `<user>__<world>__<robot>__<YYYYmmdd-HHMMSS>`.
8. **Laps**, for each lap:
   - wait `prestart_wait_s`
   - Nav2 `NavigateToPose` to the goal in `map`
   - monitor success, timeout, stuck and flip, and publish `/eval/events`
   - cancel the goal and send zero cmd_vel
   - teleport the robot to the start (zero velocities; quadruped goes back to its default joint pose)
   - clear both costmaps (`clear_entirely_*`)
   - AnyTraverse is never restarted, so its history persists
9. **Finish**:
   - stop the recorder and move the bag from the staging volume to the host `data/bags/`
   - write `data/runs/<run>.json` (user, world, robot, pair, prompts, per-lap result/time/path length/HOC count from `/state` hoc_req rising edges + `/human_call` events, git SHAs) and regenerate `data/index.json`
   - tear down Isaac and compose

## Robots and Nav2 (`config/sim/<robot>/` in the submodule)
- **Each folder holds**:
  - `nav2_params.yaml` (from the warthog template, `use_sim_time: true`, frames as above)
  - `anytraverse.yaml` + `pipelines/` (copied unchanged; only topic names updated)
  - `anytraverse_<robot>.json`, the Foxglove layout (generated from one template; only the `/<robot>/` prefix differs)
  - footprint and limits from the robot's dimensions
- **MPPI**: DiffDrive for wheeled robots, Omni for quadrupeds. vx_max and accel limits tuned per robot to sane speeds, not crawling:
  - Jackal ~1.5 m/s, Husky ~1.0, Warthog ~2.0, Scout Mini ~1.5, Spot ~1.2, Go2 ~1.0
  - velocity_smoother and the gating chain matched to those limits
  - critic weights reviewed against the Nav2 MPPI tuning guide
- **Planner**: SmacPlannerHybrid, with REEDS_SHEPP or DUBIN and the turning radius set per kinematics (tiny for skid-steer and omni).
- **Sensors on each robot**: camera front-mounted, tilted 8–15° down. OS1 lidar on a top mast with clear 360° view. Heights per robot.

## Foxglove
- **HOC panel extension** `anytraverse.hoc-panel`: a text box plus two buttons. "Send HOC" calls `/human_call` with `{prompt:<text>}`, and "OK" calls it with `{prompt:"ok"}`. It shows the response and prefs.
- **Layout**: based on the gist, with the CallService panel replaced by the HOC panel. Center has tabs: onboard cam, follow cam, and 3D (URDF, costmaps, plan, lidar). Side panels: AnyTraverse state, gauges, trav/unc maps, cmd_vel plots. Removed: hound/flir and unused topics.
- **Risk**: Foxglove docs say local `.foxe` install may need a developer seat on the web app. Docs will cover the desktop app (`.foxe` double-click) as the fallback.

## Phases (feature branch each → merge to `main`, tag at gates; commit small)
0. **Bootstrap + spike** (`feat/bootstrap`):
   - git and LFS setup, CLAUDE.md, PRD, pixi, submodules
   - **Spike gate**: headless Isaac 6.2 via bringup with rmw_zenoh. Your fork's README says the 6.1 bridge can't do Zenoh; the 6.2 code reads RMW from env on Linux and upstream LD_PRELOADs conda rmw_zenoh. Fallback: Isaac on FastDDS + `zenoh-bridge-ros2dds`.
   - Also check: sim_control load_world/spawn/set_entity_state on an articulation, and the topics visible in a container.
1. **Assets** (`feat/assets`): copy worlds plus nav data (LFS), build the 4 wheeled robot USDs with sensors and graphs, and import Spot/Go2. Smoke test: teleop each robot in w1 and check topics and TF.
2. **Isaac app** (`feat/isaac-app`): eval_app, follow cam, odom≡world, Spot flat and Go2 rough controllers (height scan), reset service fallback.
3. **ROS stack** (`feat/ros-stack`, submodule branch): compose overrides, per-robot configs and tuning, robot_state_publisher, semantic-layer fixes + tests (fork branch).
4. **Orchestrator + TUI + data** (`feat/orchestrator`): runner state machine, recorder, metadata/index, `.env` name flow. Unit tests for naming, metadata and grid status.
5. **Foxglove** (`feat/foxglove`): HOC panel extension and per-robot layouts.
6. **Docs + tuning** (`feat/docs`): docs site (setup, fetching worlds, running, adding a robot/world, troubleshooting, data format), per-robot drive and tuning passes.

## Risks to flag as hit
- **VRAM**: 20 GB A4500 shared by Isaac (2 cams + lidar) and AnyTraverse models.
  - Mitigation: modest render resolutions and rates, set in params.
- **Asset licensing**: Spot/Go2 USDs from NVIDIA assets in a public repo may have redistribution limits. Fallback: a fetch script instead of committing them.
- **Spot flat policy on slopes**: may fall. The protocol counts it as a failed lap.
- **Disk**: only 129 GB free on `/mnt/toshiba_hdd`. LFS copies of the worlds add ~5 GB, plus the bags.
- **GitHub repo**: creating the repo and pushing is outward-facing, so I'll ask for the repo name and visibility before the first push.

## Verification
- **Unit**: `pixi run test` covers params parsing, bag naming, metadata/index, grid status and the `.env` flow. Semantic layer: colcon gtests for the reset clearing tiles and for optical-frame projection (fake cloud + CameraInfo → expected pixels).
- **Spike (phase 0)**: `ros2 topic list` from a container shows `/clock` from headless Isaac over Zenoh. `ros2 service call /load_world …` and `/spawn_entities …` work.
- **Per robot**: teleop on `/<robot>/cmd_vel` moves it. `/odom` and TF `map→odom→base_link→camera_optical_frame/lidar` are consistent. Lidar points overlay on the camera in Foxglove. Spot and Go2 walk ~20 m on w1 without falling.
- **End-to-end**: `pixi run eval` → TUI → jackal×w1 → 2 laps complete. Then check:
  - teleport works without restarts
  - the costmaps are empty after the reset
  - the bag is in `data/bags/` with the correct name
  - `data/runs/*.json` is written and the grid cell turns green
  - the HOC panel's Send/OK reach `/human_call`, and the lap-2 HOC count ≤ lap 1

## Spike findings (phase 0, 2026-12-11)
| Check | Result | Consequence |
|---|---|---|
| Isaac 6.2 bridge over Zenoh via stock `isaacsim_bringup` | **fails**: `run_isaacsim.py` strips pixi paths, so no `librmw_zenoh_cpp`, and sim_control can't import rclpy | `tools/run_isaac.sh` starts Isaac from a clean env with Isaac's internal Jazzy libs + a 3-lib shim ament prefix (`librmw_zenoh_cpp`, `libzenohc`, `libtracetools`). The bringup launch passes `standalone` through that wrapper |
| Full pixi env for Isaac | fails (conda libs shadow Isaac python: `No module named zlib`) | never put `$CONDA_PREFIX/lib` on Isaac's `LD_LIBRARY_PATH` |
| `/clock` + all `simulation_interfaces` services from the pixi side | **OK** over Zenoh | — |
| `/load_world` (w5, 0.5 GB usdz) | OK, ~20 s; requires sim stopped/paused; **replaces the stage**, so graphs added beforehand are gone | `/clock` graph lives in the robot USD (spawned after the world) |
| `/spawn_entities` robot USD at pose | OK | — |
| `/set_entity_state` on the robot root Xform | no effect on physics (root Xform stays put; bodies keep driving) | custom `/eval/reset_robot` service in `eval_app.py` (articulation API, main-thread queue) |
| `/set_entity_state` on the articulation root link while playing | **crashes Isaac** | same as above; never call it on robot links |
| Empty stage FPS | ~220–250 | — |
| w5 + jackal (no camera/lidar render), headless | ~29 Hz app loop, Isaac ~4 GB VRAM | sensor rendering and the optimisations are measured in phase 1/2 |
| Crash reporter | uploads minidumps to NVIDIA by default | `eval_app` sets `/crashreporter/enabled=false` |

## Implementation changes vs. plan (2026-12-11) — flagged to the maintainer
| Topic | Plan | Implemented | Why |
|---|---|---|---|
| Go2 policy | Isaac Lab rough checkpoint + 187-ray height scan | Isaac Sim 6.2 **bundled flat** Go2 policy (same as Spot) via `RobotPolicyRunner` | Bundled, no custom MLP/height-scan code to maintain. Rough can be added later if slopes defeat it |
| Legged physics rate | 60 Hz | Policy training rate (Spot 500 Hz, Go2 200 Hz) | Policies are only stable at their training dt. Measured RTF: Spot 0.4, Go2 0.65 (wheeled 0.98) |
| Legged assets | Commit to LFS | Referenced by URL from NVIDIA's asset server, cached at run time | Avoids redistributing NVIDIA assets; needs internet on first run |
| Legged URDF (Foxglove) | Full description | Box body + sensor frames | No URDF ships with the Isaac assets |
| Rosbag | Recorder container + move to host | `ros2 bag record` on the host (pixi) straight into `data/bags/<run>/` | Same result, no copy step, no extra container |
| Zenoh router | zenohd container | `rmw_zenohd` on the host (started by `pixi run eval` if port 7447 is free) | Isaac and containers both reach it on loopback; one less image |
| ROS stack compose | Override of the submodule compose | Own `docker/compose.sim.yaml` reusing the submodule Dockerfiles | Submodule compose depends on real-robot services (sensors, hound controller) |
| HOC logging | `/human_call` service events | HOC panel also publishes the prompt on `/human_call/log` (std_msgs/String) | Service introspection is not enabled in anytraverse_ros (left unchanged) |
| HF weights | Explicit seeding step | `HF_HUB_OFFLINE=0` on the `anytraverse-hf-cache` volume: first run downloads, later runs reuse | Simpler; same docker volume |
| Isaac rates | timeline rate | `RenderingManager.set_dt(1/render_hz)` + `SimulationManager.set_physics_dt` | Only this gives real time (RTF 0.98 at 20 Hz with 2 cameras + OS1) |
| Odometry | odom ≡ world | Isaac odom starts at the spawn pose; static `map→odom` = spawn pose | Isaac's odometry node is relative to its first pose; teleport returns to the same pose |

### Semantic segmentation layer: fixed (branch `fix/sim-eval`, e68264a, 15/15 + 7/7 gtests)
1. `clear_costmap` did nothing: `reset()` now clears every `SegmentationBuffer` tile map.
2. "Projected twice": with `camera_optical_frame: ""` the code always applied `opticalFromPhysical()`, so a
   CameraInfo frame that was already REP-103 optical got its axes swapped a second time. Now a frame named
   `*optical_frame`/`*_optical` is treated as optical. All sim configs also set `camera_optical_frame` explicitly.
   Real robots: check that `camera_optical_frame` is set in `config/warthog` / `config/hound`.
Not changed but worth knowing: in `config/warthog` the global costmap `tile_map_decay_time` is 3.0 s (its comment
says "whole run"), and local vs. global `pointcloud_topic` differ (`/warthog/ouster/points` vs `/warthog/lidar/points`).

## Changes 2026-12-12 (maintainer requests)
| Topic | Decision |
|---|---|
| Repo | Public GitHub repo `sattwik-sahu/anytraverse-isaac-eval`; containers branch `sim/isaac-eval` pushed; semantic layer from the fork `sattwik-sahu/semantic_segmentation_layer@fix/sim-eval` |
| LFS fetch | `.lfsconfig` excludes only `assets/worlds/**/*.usdz` (nav data and policies always come with the clone) |
| Init prompts | One per world in `params/experiment.yaml` (from each world's surfaces/obstacles); global `init_prompt` is the fallback |
| Bag | `bag.profile: lite` (default; drops lidar points + global costmap) or `full` (`bag.full_topics` added); per session `pixi run eval -- --bag full`; profile stored in the run record |
| Go2 policy | Blind (48-dim, same IO as the bundled policy) offroad policy trained with Isaac Lab 3.0 (container `nvcr.io/nvidia/isaac-lab:3.0.0`, PhysX) on waves / slopes ≤ 22° / 1–6 cm rough ground, stock randomizations; `training/go2_rough/`; weights in `assets/policies/go2_offroad/` (LFS); `policy: go2_offroad` |
| Robots | Visible lidar mast (USD + URDF, render only). Materials verified for all six (`tools/render_robot_preview.py`); the Jackal is black by design |
| Docs | Zensical site from `docs/` (wiki pages moved there), deployed to GitHub Pages on pushes to `main` touching `docs/**` |

## Changes 2026-12-12b (maintainer)

| Topic | Decision |
|---|---|
| Robot set | 5 robots: husky, warthog, **scout_v2** (AgileX Scout 2.0, outdoor; `ugv_gazebo_sim` `scout_v2.xacro`), spot, go2. Jackal removed; Scout Mini (indoor) replaced by Scout 2.0 |
| Lidar mast | Per robot, low: 5 cm on the dogs, 8 cm Scout, 12 cm Husky, 15 cm Warthog. Lowest beams hit the robot's front deck; those points are behind the camera so the semantic layer drops them |
| Camera body | Isaac's `Sensors/Luxonis/OAK-D_Pro_W_PoE` mesh referenced under `camera_link` (its own cameras/IMU deactivated), lens 5 mm behind our optical centre; box visual in the URDF for Foxglove |
| Training physics | PhysX kept (deployment is Isaac Sim PhysX). Newton (`PHYSICS=newton_mjwarp`) measured ~13 % faster per iteration; available in `train.sh`, not used for the shipped policy |

## Changes 2026-12-13 (maintainer)

| Topic | Decision |
|---|---|
| Build vs run | Supersedes "ONE command". `pixi run build` (= `build-ros` colcon + `build-images` for missing docker images, default buildx builder; `--force` rebuilds) is run once and after pulls; `pixi run eval` never builds and stops with a pointer to `pixi run build` if anything is missing |

## Changes 2026-12-20 (maintainer)

| Topic | Decision |
|---|---|
| Loading vs experiment | Decoupled, because more experiments will follow. `session.py` loads robot + world + stack, `experiment.py` has what every experiment shares (bag, record, cleanup), `populate_history.py` is the first experiment, "Populate History and Re-run". `pixi run sim` keeps a session open; `pixi run eval` joins it, or opens its own. Joining restarts AnyTraverse, so no memory leaks from one experiment into the next |
| Experiment manager | `pixi run eval` opens a TUI: name (first time only), experiment (title + dim one-line description), robot × world grid |
| Remotes | Lab GitLab `sattwik21/anytraverse-isaac-experiments` has everything including all LFS files, for MOON Lab members; GitHub hosts the public code and the docs site |
| Images | `pixi run build` rebuilds a docker image when its sources in the containers submodule changed (fingerprint in an image label), not only when it is missing |
| Robot set | Spot replaced by **Unitree Go1** with the maintainer's policy. 5 robots: husky, warthog, scout_v2, go1, go2 |
| Init prompt | `ground: 1` in every world: the paper assumes next to no prior knowledge |
| Speed | All robots run at about real time |
| Teleop | `twist_mux`: the operator's Foxglove Teleop (priority 100) beats AnyTraverse + Nav2 (10); autonomy returns 1 s after the last command. Takeovers are counted per lap |
| Ditches | They stay in the worlds: the robot will meet them in the real world too. Handling: `drop_fill_distance` in the semantic layer, prompts, then teleop |
| Semantic layer | Same settings for every robot: 120 s memory, newest look decides, footprint clearing, drop fill 2 m ([why](reference/semantic-layer.md)) |
| Nav2 | Diff-drive models for all; Reeds-Shepp planning with a high reverse penalty, so robots back out only where they can't turn |
| Bags | `lite` is small (2 Hz images), `full` adds everything for videos. The evaluator's name is in the bag name, its metadata and the record |
| Foxglove | One layout per robot, named `anytraverse_<robot>.json`, generated from `foxglove/layout_template.json` |
| Videos | `tools/render_run_video.py` replays a full bag in 1080p with costmap and path on the real ground |
| Dog policies | `go1_fast` and `go2_fast`: trained on from `go1_bare` for commands up to 2 m/s, exported with LEAPP, Git LFS. The training code stays outside this repo. Older policies remain as 1 m/s alternatives |
| Top speeds | Dogs 2.0 m/s; wheeled robots 80 % of the manufacturer's top speed (Husky 0.8, Scout 2.0 1.2, Warthog 4.0 m/s) |
| Policies (2026-12-21) | Only `go1_fast` and `go2_fast` remain; the older policies, the bundled-policy path and `training/go2_rough/` are removed |
| Free canvas (2026-12-22) | `pixi run spawn`: robot + world + robot topics + Isaac's ROS 2 services only, no containers. The AnyTraverse stack (`stack.py`: compose + twist_mux + map PNGs + bag throttle) is an extension on a session: on with `pixi run sim`; `eval` adds it to an open `spawn` and takes it down at the end. `sim` and `eval` behave as before |
