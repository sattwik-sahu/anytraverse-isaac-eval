# Setup (once per machine)

Requirements: Linux x86-64, NVIDIA RTX GPU (≥16 GB VRAM recommended: Isaac Sim and AnyTraverse share it), recent
driver, Docker with the NVIDIA container toolkit, Git LFS, [pixi](https://pixi.sh) ≥ 0.68, internet on the first run.

1. **Isaac Sim 6.2.0** (standalone): unpack it, e.g. to `~/isaacsim`. If it is elsewhere, `pixi run eval` asks for
   the path once and stores it in `.env`.
2. **Clone with submodules, skip the big worlds**:
   ```bash
   git clone --recurse-submodules <repo-url> isaaclab_experiments && cd isaaclab_experiments
   ```
   `.lfsconfig` excludes `assets/worlds/**` from the default LFS fetch. Pull only the worlds you will run:
   ```bash
   git lfs pull --include "assets/worlds/w1_subtropical_wet/**"
   ```
3. **Run** `pixi run eval`. On the first run it:
   * installs the pixi environment (ROS 2 Jazzy, Zenoh, Textual, …) and builds the host ROS packages
   * asks for your name and stores it in `.env` (gitignored; it goes into your run records)
   * builds the docker images (AnyTraverse, Nav2, Foxglove bridge). This takes long, but only once.
   * on the first experiment, AnyTraverse downloads its model weights into the `anytraverse-hf-cache` docker volume
