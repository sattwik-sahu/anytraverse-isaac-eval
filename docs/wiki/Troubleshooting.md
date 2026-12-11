# Troubleshooting

Every process of a run logs to `data/logs/<run_id>/`: start with `isaac.log`, `containers.log`.

* **"world … not downloaded"**: `git lfs pull --include "assets/worlds/<world>/**"`.
* **Stuck at "waiting for AnyTraverse /trav_map"** on the first run: the model weights are downloading into the
  `anytraverse-hf-cache` volume (`containers.log`). Offline machines: copy that volume from a machine that has it.
* **Isaac Sim slow / low RTF**: the knobs are `sim.render_hz` / `sim.physics_hz` in `params/experiment.yaml`.
  Legged robots run physics at their policy's training rate (Spot 500 Hz), so their RTF is lower by design.
* **Port 7447 / 8765 busy**: another Zenoh router or Foxglove bridge is running. The eval reuses an existing Zenoh
  router; stop any other Foxglove bridge.
* **Foxglove shows no robot model**: the bridge serves meshes from `assets/robots` (`package://anytraverse_sim_robots/…`).
  Check that the layout's 3D panel has `/<robot>/robot_description` enabled.
* **Leftover containers after a crash**: `docker compose -f docker/compose.sim.yaml down`.
