![Husky, Go2, Warthog, Spot and Scout 2.0 in the w3 foothills](docs/assets/hero.jpg)

# AnyTraverse × Isaac Sim — experimental evaluation

Shareable pipeline to evaluate [AnyTraverse](https://github.com/sattwik-sahu/anytraverse_ros) (traversability +
human operator calls + scene history) in six offroad Isaac Sim 6.2 worlds with five robots.

```bash
git clone --recurse-submodules https://github.com/sattwik-sahu/anytraverse-isaac-eval.git
cd anytraverse-isaac-eval
git lfs pull --include "assets/worlds/w5_scrubland_windy/**"   # worlds are fetched one by one
pixi run build                                                  # once: ROS packages + docker images (~14 GB)
pixi run eval                                                   # run experiments
```

**Documentation:** <https://sattwik-sahu.github.io/anytraverse-isaac-eval/>: setup, quick start, tutorials, every
parameter, troubleshooting. Sources are in `docs/`; preview them locally with `pixi run -e docs docs`.

Design decisions: [`docs/PRD.md`](docs/PRD.md).
