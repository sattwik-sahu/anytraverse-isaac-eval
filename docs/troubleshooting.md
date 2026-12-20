# Troubleshooting

!!! tip "Start with the logs"
    Every process of a run writes a log in `data/logs/<run_id>/`. The two most useful are `isaac.log` (Isaac
    Sim) and `containers.log` (AnyTraverse, Nav2, Foxglove bridge). Attach the folder when you report a problem.

## Before the grid

??? failure "`permission denied while trying to connect to the Docker daemon socket`"
    Your user isn't in the `docker` group: `sudo usermod -aG docker $USER`, log out and in, and check with
    `docker run --rm hello-world`.

??? failure "`could not select device driver "nvidia"` / containers don't see the GPU"
    Install the [NVIDIA container toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html),
    run `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker`, then check with
    `docker run --rm --gpus all ubuntu nvidia-smi`.

??? failure "Image build fails or takes forever"
    `pixi run build` builds three images (~14 GB: AnyTraverse 9, Nav2 4, Foxglove 1; the 34 GB Isaac Lab image
    is training-only). It needs internet and disk space where Docker keeps its data; run it again after a failure.
    If it starts from scratch although you built before, your active buildx builder isn't `default`: the script
    already forces `BUILDX_BUILDER=default`, so check `docker buildx ls`.

??? failure "`Not built yet: run pixi run build` / `docker images not built`"
    `eval` never builds. Run `pixi run build` once (and after pulling changes).

??? failure "`Isaac Sim 6.2 not found at …`"
    Give the folder that contains `python.sh` (e.g. `/home/you/isaacsim`). It's stored as `ISAACSIM_PATH` in `.env`.

??? failure "`pixi run build` fails"
    Usually a stale build after pulling: `rm -rf ros2_ws/build ros2_ws/install` and run `pixi run build` again.

## Starting

??? failure "`a simulation is already running` / `another pixi run eval is running`"
    Only one at a time. Stop the other one with ++ctrl+c++ in its terminal. A crashed one releases itself.

??? failure "`the running simulation has … in …`"
    `eval` uses the sim you opened with `pixi run sim`. For another robot or world, stop that sim first.

## When picking a cell

??? failure "`cannot run: world … not downloaded`"
    Download it: `git lfs pull --include "assets/worlds/<world>/**"`.

??? failure "`cannot run: no Nav2/AnyTraverse config for …`"
    The containers submodule is missing or stale: `git submodule update --init --recursive`.

## During bring-up

??? failure "Stuck at *waiting for AnyTraverse /trav_map*"
    On the **first** run the model weights are downloading into the `anytraverse-hf-cache` volume; check
    `containers.log`. If it shows `Reqwest error: builder error`, your compose file is missing
    `HF_HUB_DISABLE_XET: "1"` (pull the latest repo). Offline machines: copy the volume from a machine that has
    it (see [Environment → Docker volume](parameters/environment.md#docker-volume)) and set `OFFLINE=1`.

??? failure "`address already in use` on 7447 or 8765"
    Port 7447: another Zenoh router is running. The eval reuses one that's already running, so this only happens
    if something else holds the port. Port 8765: another Foxglove bridge is running; stop it.

??? failure "Isaac Sim exits right away, or *CUDA out of memory*"
    Isaac Sim and AnyTraverse share the GPU (16 GB recommended). Close other GPU programs and check what is using
    memory with `nvidia-smi`. A smaller `sim.follow_cam_res` helps a little.

??? failure "Nothing on any topic / containers can't see Isaac"
    All parts must use the same `ROS_DOMAIN_ID` (default 0) and `rmw_zenoh_cpp`. Don't override
    `RMW_IMPLEMENTATION` in your shell. Check with `pixi run ros2 topic list` while a run is up.

## During laps

??? failure "Foxglove shows no robot model"
    The bridge serves meshes from `assets/robots` (`package://anytraverse_sim_robots/…`). In the 3D panel,
    enable `/<robot>/robot_description`. If meshes are missing, run `git lfs pull` (robot meshes are LFS files).

??? failure "Foxglove refuses the HOC panel extension"
    Use the Foxglove **desktop app**: double-click `foxglove/anytraverse-hoc-panel.foxe`. The web app may need an
    organisation seat for local extensions.

??? failure "The robot doesn't move"
    - In Foxglove, check that `/state` doesn't show a pending HOC (red panel). Answer it.
    - `pixi run ros2 topic hz /<robot>/cmd_vel`: if nothing arrives, check Nav2 in `containers.log`
      (`Start occupied` means the costmap marks the robot's own cell as an obstacle, often from an unknown surface
      next to the start; answer the HOC with the surface name).
    - Legged robots stop when `cmd_vel` is silent for 0.5 s; that's by design.

??? failure "Lap ends as `stuck` again and again in one place"
    Look at the traversability overlay: AnyTraverse probably marks the ground in front as untraversable and no HOC
    was raised (the region of interest saw known terrain). That's a real result. Note it, don't drive the robot.

??? failure "Sim is very slow"
    All robots run at about real time on an RTX A4500. `data/logs/<run>/isaac.log` shows the frame rate (target 20).
    Timeouts use sim time, so results stay valid on a slower machine. To speed it up, lower `sim.render_hz`
    ([Experiment](parameters/experiment.md#sim)).

## After a crash

??? failure "Leftover containers or processes"
    ```bash
    docker compose -f docker/compose.sim.yaml down
    pgrep -af "eval_app.py|rmw_zenohd|ros2 bag"     # check, then kill those PIDs if they are from the crashed run
    ```

??? failure "The record says `aborted` but I didn't press Ctrl+C"
    `error` in `data/runs/<run>.json` says why, and the logs in `data/logs/<run>/` have the details.
