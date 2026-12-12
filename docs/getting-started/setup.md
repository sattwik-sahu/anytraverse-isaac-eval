# Setup (once per machine)

## What you need

| | |
|---|---|
| OS | Linux x86-64 (tested: Ubuntu 22.04/24.04) |
| GPU | NVIDIA RTX, **≥ 16 GB VRAM** recommended (Isaac Sim and AnyTraverse's models share it), recent driver |
| RAM / disk | ≥ 32 GB RAM; ~40 GB free disk (Isaac Sim 15, docker images 14, one world 0.5–1.1 GB, bags ~3 MB/s) |
| Software | [Docker](https://docs.docker.com/engine/install/) + [NVIDIA container toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), [Git LFS](https://git-lfs.com), [pixi](https://pixi.sh) ≥ 0.68 |
| Network | Internet on the first run (docker images, ROS packages, model weights) |

!!! warning "Docker without sudo"
    `pixi run eval` starts containers itself. Your user must be in the `docker` group
    (`sudo usermod -aG docker $USER`, then log out and back in). Check with `docker run --rm hello-world`.

## 1. Isaac Sim 6.2.0

Download the **standalone** Isaac Sim 6.2.0 for Linux from NVIDIA and unpack it, for example to `~/isaacsim`
(the default path). If you put it elsewhere, `pixi run eval` asks for the path once and saves it in `.env`.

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
    The six world files are 0.5–1.1 GB each, so `.lfsconfig` skips them on clone. Download only the worlds
    you will run:

    ```bash
    git lfs pull --include "assets/worlds/w1_subtropical_wet/**"
    git lfs pull --include "assets/worlds/**"          # all six (~5 GB)
    ```

    If you pick a world that isn't downloaded, the eval tells you this exact command.

## 3. First run

```bash
pixi run eval
```

On the first run it:

1. installs the pixi environment (ROS 2 Jazzy, Zenoh, Textual, rosbag2, …) and builds the host ROS packages
   (a few minutes);
2. asks for **your name** (it goes into your run records) and stores it in `.env`, together with the Isaac Sim path;
3. builds the three docker images (AnyTraverse, Nav2, Foxglove bridge). This takes **20–40 min, but only once**;
4. shows the [experiment grid](../tutorials/run-an-evaluation.md#1-the-grid).

On the first experiment, AnyTraverse downloads its model weights (~2 GB) into the `anytraverse-hf-cache` docker
volume. Later runs use the cache.

!!! note "`.env` is personal"
    `.env` is gitignored. To change your name later, edit `EVALUATOR_NAME` in it (see
    [Environment](../parameters/environment.md)).

## 4. Foxglove

You watch the robot and answer AnyTraverse's calls in [Foxglove](https://foxglove.dev). Use the web app
(<https://app.foxglove.dev>) or, better, the **desktop app**, which installs local extensions without a paid seat.
The [run tutorial](../tutorials/run-an-evaluation.md#3-foxglove) shows how to connect.

Next: **[Quick start](quickstart.md)**.
