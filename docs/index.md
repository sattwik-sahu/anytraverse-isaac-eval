# AnyTraverse × Isaac Sim evaluation

![Husky, Go2, Warthog, Spot and Scout 2.0 in the w3 foothills](assets/hero.jpg)

Run [AnyTraverse](https://github.com/sattwik-sahu/anytraverse_ros) in six offroad Isaac Sim 6.2 worlds with five robots,
and record what it does.

AnyTraverse marks what the robot may drive on from the camera image, using a vision-language model and a prompt
such as `grass: 1; rock: -1`. When it is unsure, it asks a human for help: a **human operator call (HOC)**. It
remembers your answers (scene history), so in a place it has seen before it should ask less often.

Each experiment drives one robot from a start to a goal in one world, **N laps** in a row (default 2). Between laps
the robot is teleported back to the start and the Nav2 costmaps are cleared. AnyTraverse keeps its history, so the
HOC count in lap 2 shows what history saves.

```bash
pixi run eval   # the only command you need
```

| | | |
|---|---|---|
| ![w1](assets/worlds/w1_subtropical_wet__overview_ne.jpg) **w1** subtropical, wet | ![w2](assets/worlds/w2_woodland_dry__overview_ne.jpg) **w2** woodland, dry | ![w3](assets/worlds/w3_foothills_morning__overview_ne.jpg) **w3** rocky foothills |
| ![w4](assets/worlds/w4_forest_trail_fog__overview_ne.jpg) **w4** forest trail, fog | ![w5](assets/worlds/w5_scrubland_windy__overview_ne.jpg) **w5** rocky scrubland | ![w6](assets/worlds/w6_snow_conifer__overview_ne.jpg) **w6** snow, conifers |

## Where to start

<div class="grid cards" markdown>

- **[Setup](getting-started/setup.md)**: what your machine needs, once.
- **[Quick start](getting-started/quickstart.md)**: your first experiment in 10 minutes.
- **[Run an evaluation](tutorials/run-an-evaluation.md)**: the grid, Foxglove, laps, what you get.
- **[Parameters](parameters/index.md)**: every knob, by file.
- **[Troubleshooting](troubleshooting.md)**: when something doesn't start.

</div>

!!! info "For evaluators"
    You only need **[Setup](getting-started/setup.md)**, the **[Quick start](getting-started/quickstart.md)**,
    the **[HOC tutorial](tutorials/hoc.md)** and **[Send your results](tutorials/send-results.md)**.
    Everything else is for whoever designs the experiment.
