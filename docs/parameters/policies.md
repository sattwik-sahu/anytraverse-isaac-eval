# Locomotion policies

Legged robots turn `/<robot>/cmd_vel` into joint targets with an RL policy, run inside the eval app
(`isaac/quadruped_controller.py`). The robot's `policy:` key in [specs.yaml](robots.md) names a folder in
`assets/policies/` (Git LFS):

| Key | Robot | Top speed |
|---|---|---|
| `go1_fast` | Go1 | 2 m/s |
| `go2_fast` | Go2 | 2 m/s |

![Go1 at 2 m/s in w3](../assets/gifs/go1_w3_fast.gif){ width="400" }

*Go1 at 2 m/s in w3, driven by teleop.*

| Setting | Value |
|---|---|
| Command timeout | 0.5 s without `cmd_vel` → the command is zero (the robot stands) |
| Speed clip | `max_speed` from specs.yaml for vx/vy; ±2 rad/s for wz |
| Physics | 200 Hz while a dog is loaded (replaces `sim.physics_hz`); the policy acts at 50 Hz |
| After a teleport | the policy restarts from its default standing pose |

## How they were made

Both are **blind** (no camera, no height map): they only feel the robot's own state. Both started from a Go1 offroad
policy and were trained on with PPO (Isaac Lab 3.0, Newton physics) for forward commands up to 2 m/s, on rough ground
and slopes with random friction. The Go2 was trained with its own body, masses
and motor limits. The training code lives outside this repo.

Falls in a 20 s test of 2048 robots on the training ground, which is harder than the worlds here:

| | Go1 | Go2 |
|---|---|---|
| commands up to 1 m/s | 0.3 % | 0.7 % |
| commands of 1.5–2 m/s, all ground | 5.6 % | 11.4 % |
| commands of 1.5–2 m/s, the easiest third | 0.0 % | 0.2 % |

!!! warning "Full speed is for easy ground"
    At 1.5–2 m/s on the hardest training ground, every third to fourth robot falls. Lower `vx_max` in
    [specs.yaml](robots.md) if a dog falls in your world.

## How they run

Exported with LEAPP to ONNX and run by `isaac/leapp_policy.py` with onnxruntime on one CPU thread (0.1 ms per step).
The network input is 45 values (angular velocity, gravity direction, command, joint positions and velocities, last
action); the 10-step history lives inside the network. The knee motor limits differ per robot (`KNEE_LIMIT`).

!!! note "Small commands"
    A policy stands still when the command is smaller than about 0.33 (m/s and rad/s combined). The app scales
    smaller non-zero commands up to 0.36 and keeps their direction, so the robot drives the same curve a bit faster
    (`MIN_COMMAND` in `isaac/quadruped_controller.py`). A real robot with these policies needs the same.

## Use another policy

Put its LEAPP export (`<Task>.onnx` + `<Task>.yaml`) in `assets/policies/<name>/`, set `policy: <name>` in
[specs.yaml](robots.md), and rebuild the robot ([Add a robot](../tutorials/add-robot-or-world.md)). Its folder name
must start with the robot (`go1_…`, `go2_…`): that picks the knee limits.
