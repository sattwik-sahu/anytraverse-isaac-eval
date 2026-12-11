# Adding a robot or a world

**World**: copy `<w>.usdz` and its `nav/` folder (from offroad-isaac-worlds) to `assets/worlds/<w>/` (LFS) and add
`<w>: {pair: [s1, g1]}` under `worlds:` in `params/experiment.yaml`.

**Wheeled robot** (URDF/xacro):
1. Add an entry in `tools/robots/specs.yaml` (description source, sensor mounts, `max_speed`, `nav:` limits).
2. `pixi run -e robots python tools/prepare_description.py <robot>`: URDF + vendored meshes.
3. `pixi run tools/run_isaac.sh tools/build_robot_usd.py <robot>`: USD with camera, lidar and ROS graph, plus
   final URDF and `robot.json`.
4. `pixi run gen-configs`: Nav2 / AnyTraverse / Foxglove config in the containers submodule (`config/sim/<robot>/`).
5. Add the robot to `robots:` in `params/experiment.yaml`.

**Legged robot**: same, with `kind: legged`, `usd:` (Isaac asset path), `base_body:` and `policy:` (one of the
policies bundled with Isaac Sim: `spot`, `go2`); skip step 2.
