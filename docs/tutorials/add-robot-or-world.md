# Add a robot or a world

For maintainers. Evaluators never need this.

## A world

Worlds come from the offroad world generator (`offroad-isaac-worlds`). Each one is a `.usdz` plus a `nav/` folder
(spawn/goal points, heightmap, occupancy, metadata).

1. Copy them into the repo (the `.usdz` and `.npy` are tracked by Git LFS through `.gitattributes`):
   ```bash
   mkdir -p assets/worlds/w7_desert
   cp <src>/w7_desert/w7_desert.usdz assets/worlds/w7_desert/
   cp -r <src>/w7_desert/nav assets/worlds/w7_desert/
   ```
2. Add it to `params/experiment.yaml`:
   ```yaml
   worlds:
     w7_desert:
       pair: [s1, g1]                  # from nav/experiments.yaml
       init_prompt: "ground: 1"      # optional, this is the default
   ```
3. Commit. It appears as a new column in the grid.

!!! info "Spawn height"
    The robot is placed at the heightmap height under the start point, raised by its own `z_low` (from
    `robot.json`) plus 5 cm, so no per-world tuning is needed.

## A wheeled robot

You need a URDF or xacro with meshes.

1. **Spec**: add an entry to `tools/robots/specs.yaml` (see [Robots parameters](../parameters/robots.md)):
   ```yaml
   robots:
     my_rover:
       kind: wheeled
       xacro: {package: my_rover_description, includes: [urdf/my_rover.urdf.xacro], macro: my_rover}
       max_speed: 1.5
       lidar: {x_m: 0.0, mast_m: 0.2}
       nav: {vx_max: 1.2, wz_max: 1.5, turning_radius: 0.4}
   ```
2. **Description** → self-contained URDF and meshes under `assets/robots/share/anytraverse_sim_robots/my_rover/`:
   ```bash
   pixi run -e robots python tools/prepare_description.py my_rover
   ```
3. **USD**: imports the URDF into Isaac Sim, adds the camera, lidar (with mast) and the ROS 2 graph, and writes
   `robot.json` and the final URDF:
   ```bash
   pixi run tools/run_isaac.sh tools/build_robot_usd.py my_rover
   ```
4. **Check it renders** (writes `docs/assets/robots/my_rover.jpg`):
   ```bash
   pixi run tools/run_isaac.sh tools/render_robot_preview.py my_rover
   ```
5. **Stack configs** (Nav2, AnyTraverse, Foxglove layout) in the containers submodule:
   ```bash
   pixi run gen-configs
   ```
6. Add `my_rover` to `robots:` in `params/experiment.yaml`, and commit both repos (the submodule first).

!!! warning "Wheel joints"
    Wheels are found by **child link name containing `wheel`**. Left/right comes from the name (`left`/`right`)
    or, failing that, from the side the wheel sits on. A robot whose wheel links aren't named `*wheel*` stops the
    build with `no wheel joints (...)`.

## A legged robot

Same steps without step 2. Use `kind: legged`, the Isaac asset path in `usd:`, the body link in `base_body:`, and
a `policy:` that `isaac/quadruped_controller.py` knows (see [Locomotion policies](../parameters/policies.md)).
