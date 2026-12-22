![Husky, Go2, Warthog, Go1 and Scout 2.0 in the w3 foothills](docs/assets/hero.jpg)

# AnyTraverse × Isaac Sim — experimental evaluation

Shareable pipeline to evaluate [AnyTraverse](https://github.com/sattwik-sahu/anytraverse_ros) (traversability +
human operator calls + scene history) in six offroad Isaac Sim 6.2 worlds with five robots.

```bash
git clone --recurse-submodules https://github.com/sattwik-sahu/anytraverse-isaac-eval.git
cd anytraverse-isaac-eval
git lfs pull --include "assets/worlds/w5_scrubland_windy/**"   # worlds are fetched one by one
pixi run build     # once, and after pulling changes (docker images: ~14 GB)
pixi run eval      # run experiments: pick robot and world, answer calls in Foxglove
```

Keep one robot + world open for several runs: `pixi run sim` in one terminal, `pixi run eval` in another.
Just a robot in a world for your own ROS 2 nodes, without AnyTraverse: `pixi run spawn`.

| Go1: the ditch is marked, Nav2 plans around it | Warthog: between a boulder and trees |
|---|---|
| ![Go1 walks around a ditch in w3](docs/assets/gifs/go1_w3.gif) | ![Warthog in w3](docs/assets/gifs/warthog_w3.gif) |

Magenta: the costmap AnyTraverse makes from the camera and lidar. Cyan: the planned path. Bottom left: the prompts.

**Documentation:** <https://sattwik-sahu.github.io/anytraverse-isaac-eval/>: setup, quick start, tutorials, every
parameter, troubleshooting. Sources are in `docs/`; preview them locally with `pixi run -e docs docs`.

Design decisions: [`docs/PRD.md`](docs/PRD.md).
