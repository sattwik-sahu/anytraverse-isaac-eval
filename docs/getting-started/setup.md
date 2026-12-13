# Setup (once per machine)

## What you need

| | |
|---|---|
| OS | Linux x86-64 (tested: Ubuntu 22.04/24.04) |
| GPU | NVIDIA RTX, **≥ 16 GB VRAM** (Isaac Sim and AnyTraverse share it) |
| RAM / disk | ≥ 32 GB RAM; ~35 GB disk: Isaac Sim 15, docker images 14 (AnyTraverse 9, Nav2 4, Foxglove 1), each world 0.5–1.1, plus bags |
| Software | [Docker](https://docs.docker.com/engine/install/) + [NVIDIA container toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), [Git LFS](https://git-lfs.com), [pixi](https://pixi.sh) ≥ 0.68 |
| Network | Internet on the first run |

!!! warning "Docker without sudo"
    Add yourself to the `docker` group: `sudo usermod -aG docker $USER`, log out and in, then check
    `docker run --rm hello-world`.

!!! note "The 34 GB Isaac Lab image is not needed"
    It is only for retraining the Go2 policy ([Locomotion policies](../parameters/policies.md#retrain-or-fine-tune)).
    `pixi run build` never builds it.

## 1. Isaac Sim 6.2.0

Unpack NVIDIA's **standalone** Isaac Sim 6.2.0 for Linux to `~/isaacsim` (anywhere else: `pixi run eval` asks
for the path once).

```bash
mkdir -p ~/isaacsim && unzip isaac-sim-standalone-6.2.0-linux-x86_64.zip -d ~/isaacsim
~/isaacsim/isaac-sim.selector.sh   # optional: check it starts once (accept the EULA)
```

## 2. Clone

```bash
git lfs install
git clone --recurse-submodules https://github.com/sattwik-sahu/anytraverse-isaac-eval.git
cd anytraverse-isaac-eval
```

!!! tip "The worlds are not downloaded by default"
    Each world is 0.5–1.1 GB, so the clone skips them. Pull the ones you need:

    ```bash
    git lfs pull --include "assets/worlds/w1_subtropical_wet/**"
    git lfs pull --include "assets/worlds/**"          # all six (~5 GB)
    ```

    The eval prints this command if you pick a missing world.

## 3. Build (once)

```bash
pixi run build
```

Installs the pixi environment, builds the ROS packages and the three docker images (~14 GB, **20–40 min** the
first time). Run it again after `git pull`; images that already exist are skipped (`pixi run build-images --force`
rebuilds them).

## 4. First run

```bash
pixi run eval
```

It asks for **your name** (saved in `.env`, written into your run records), then shows the
[experiment grid](../tutorials/run-an-evaluation.md#1-the-grid). `eval` never builds anything; if something is
missing it tells you to run `pixi run build`.

The first experiment also downloads AnyTraverse's model weights (~2 GB, cached in a docker volume).

!!! note "Change your name later"
    Edit `EVALUATOR_NAME` in `.env` (gitignored; see [Environment](../parameters/environment.md)).

## 5. Foxglove

You watch the robot and answer calls in [Foxglove](https://foxglove.dev). Use the **desktop app**: it installs
local extensions without a paid seat. [How to connect](../tutorials/run-an-evaluation.md#3-foxglove).

Next: **[Quick start](quickstart.md)**.
