# Add an experiment

For maintainers. Loading a robot and a world is separate from what you do with them, so a new experiment is one small
Python file.

| Part | File (`ros2_ws/src/anytraverse_sim_eval/anytraverse_sim_eval/`) | Does |
|---|---|---|
| Session | `session.py` | loads robot + world, starts AnyTraverse, Nav2, Foxglove; stops them |
| Experiment | `experiment.py` | shared by all: joins or opens a session, records the bag, writes the run record, cleans up |
| Your trials | `populate_history.py` is the first one | what the robot does |

## 1. Write it

```python title="shuttle.py"
"""Drive to the goal and back once."""

from .experiment import Experiment


class Shuttle(Experiment):
    name = "shuttle"                                                  # in records and --experiment
    title = "Shuttle"                                                 # in the experiment manager
    description = "Drive to the goal and back, once."                 # dim, below the title

    def run_trials(self) -> None:
        s = self.session                      # s.world, s.robot, s.start, s.ros, s.sim
        for target in (s.world.point(self.cell.goal), s.start):
            t0 = s.ros.now()
            _, result = s.ros.send_goal(target)
            s.ros.wait("Nav2 to finish", result.done, timeout=900)
            self.results.append({"result": "success" if result.result().status == 4 else "failed",
                                 "sim_time_s": round(s.ros.now() - t0, 2)})
```

| You get | |
|---|---|
| `s.ros` | `send_goal`, `pose`, `now`, `wait`, `sleep_sim`, `stop_robot`, `clear_costmaps`, `event`, and counters `hoc_edges`, `human_calls`, `teleop_takeovers` |
| `s.sim.reset_robot(s.robot, s.world, s.start)` | teleport without restarting anything |
| `self.p` | everything in `params/experiment.yaml` |
| `self.results` | one dict per trial, with at least `result`; saved as `laps` in the run record |

Ctrl+C and errors need no code: the base class stops the bag, closes the session and saves what you have.

## 2. List it

```python title="cli.py"
EXPERIMENTS = {e.name: e for e in (PopulateHistory, Shuttle)}
```

## 3. Try it

```bash
pixi run build-ros
pixi run sim  -- --robot husky --world w3_foothills_morning    # terminal 1: stays open
pixi run eval -- --experiment shuttle                          # terminal 2: again and again, no reloading
```

It shows up in the experiment manager. Each experiment has its own green boxes in the grid, and the run record stores its name (`experiment`).
