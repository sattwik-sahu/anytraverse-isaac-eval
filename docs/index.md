# AnyTraverse × Isaac Sim evaluation

![Husky, Go2, Warthog, Go1 and Scout 2.0 in the w3 foothills](assets/hero.jpg)

Run [AnyTraverse](https://github.com/sattwik-sahu/anytraverse_ros) on five robots in six offroad Isaac Sim 6.2
worlds, and record what it does.

AnyTraverse finds drivable ground in the camera image with a vision-language model and a prompt like
`grass: 1; rock: -1`. When unsure, it asks a human: a **human operator call (HOC)**. It remembers the answers, so
a place it has seen should need fewer calls.

One experiment = one robot, one world, **N laps** (default 2) from start to goal. Between laps the robot goes back
to the start and the costmaps are cleared, but AnyTraverse keeps its memory: lap 2's HOC count shows what memory
saves.

```bash
pixi run build   # once, and after pulling changes
pixi run eval    # run experiments
```

| Go1: the ditch is marked, Nav2 plans around it | Warthog: between a boulder and trees |
|---|---|
| ![Go1 walks around a ditch in w3](assets/gifs/go1_w3.gif) | ![Warthog in w3](assets/gifs/warthog_w3.gif) |

Magenta: the costmap AnyTraverse makes from the camera and lidar. Cyan: the planned path. Bottom left: the prompts.

## The worlds

| | | |
|---|---|---|
| ![w1](assets/worlds/w1_subtropical_wet__overview_ne.jpg) **w1** subtropical, wet | ![w2](assets/worlds/w2_woodland_dry__overview_ne.jpg) **w2** woodland, dry | ![w3](assets/worlds/w3_foothills_morning__overview_ne.jpg) **w3** rocky foothills |
| ![w4](assets/worlds/w4_forest_trail_fog__overview_ne.jpg) **w4** forest trail, fog | ![w5](assets/worlds/w5_scrubland_windy__overview_ne.jpg) **w5** rocky scrubland | ![w6](assets/worlds/w6_snow_conifer__overview_ne.jpg) **w6** snow, conifers |

## Where to start

<div class="grid cards" markdown>

- **[Setup](getting-started/setup.md)**: once per machine.
- **[Quick start](getting-started/quickstart.md)**: first experiment in 10 minutes.
- **[MOON Lab members](getting-started/moon-lab.md)**: clone everything from our GitLab.
- **[Run an evaluation](tutorials/run-an-evaluation.md)**: grid, Foxglove, laps, outputs.
- **[Parameters](parameters/index.md)**: every setting, by file.
- **[Troubleshooting](troubleshooting.md)**: when something doesn't start.

</div>

!!! info "Evaluators only need four pages"
    [Setup](getting-started/setup.md), [Quick start](getting-started/quickstart.md),
    [HOC tutorial](tutorials/hoc.md), [Send your results](tutorials/send-results.md).
