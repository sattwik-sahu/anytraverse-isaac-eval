# MOON Lab: clone from our GitLab

In the lab network, clone from the lab's GitLab. It has the same code as GitHub **and all big files** (worlds, robots,
policies) without download limits.

You need [Docker, Git LFS, pixi and Isaac Sim 6.2](setup.md#what-you-need), and your
[SSH key in GitLab](https://docs.gitlab.com/user/ssh/).

```bash
git lfs install
git clone --recurse-submodules ssh://git@172.28.129.5:2424/sattwik21/anytraverse-isaac-experiments.git
cd anytraverse-isaac-experiments
git lfs pull --include "assets/**" --exclude ""    # all worlds, robots and policies (~5 GB)

pixi run build                                     # once, and after every git pull
pixi run eval                                      # enter your name, choose an experiment, go
```

Then follow the [Quick start](quickstart.md) from step 2.

!!! tip "Only need one world?"
    `git lfs pull --include "assets/worlds/w3_foothills_morning/**" --exclude ""`

## Update

```bash
git pull --recurse-submodules
git lfs pull --include "assets/**" --exclude ""
pixi run build
```

## Already cloned from GitHub?

Switch to the lab's GitLab; your runs and bags stay where they are:

```bash
git remote set-url origin ssh://git@172.28.129.5:2424/sattwik21/anytraverse-isaac-experiments.git
git pull --recurse-submodules
git lfs pull --include "assets/**" --exclude ""
```

!!! note "Internet is still needed once"
    The submodules (GitHub), the docker base images and AnyTraverse's model weights come from the internet on the first
    build and run.

Trouble? `Permission denied (publickey)` means your SSH key isn't in GitLab yet.
`Connection timed out` means you aren't in the lab network.
