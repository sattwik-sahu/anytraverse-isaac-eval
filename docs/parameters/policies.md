# Locomotion policies

Legged robots turn `/<robot>/cmd_vel` into joint targets with an RL policy, run
inside the eval app (`isaac/quadruped_controller.py`). The robot's `policy:` key in
[specs.yaml](robots.md) chooses one:

| Key | Robot | Where the weights come from | Terrain it was trained on |
|---|---|---|---|
| `go1_fast` | Go1 | **this repo**: `assets/policies/go1_fast/` (Git LFS) | offroad, up to 2 m/s |
| `go2_fast` | Go2 | **this repo**: `assets/policies/go2_fast/` (Git LFS) | offroad, up to 2 m/s |
| `go1_bare` | Go1 | **this repo**: `assets/policies/go1_bare/` (Git LFS) | offroad, robot without payload |
| `go1_payload` | Go1 | **this repo**: `assets/policies/go1_payload/` | offroad, 0–4 kg payload on the back |
| `go2` | Go2 | bundled with Isaac Sim (same) | flat |
| `go2_offroad` | Go2 | **this repo**: `assets/policies/go2_offroad/` (Git LFS) | rolling offroad terrain, like the eval worlds |

The robots use `go1_fast` and `go2_fast`. The others are slower (1 m/s) alternatives.

| Setting | Value |
|---|---|
| Command timeout | 0.5 s without `cmd_vel` → the command is zero (the robot stands) |
| Speed clip | `max_speed` from specs.yaml for vx/vy; ±2 rad/s for wz |
| Physics | the policy's training rate replaces `sim.physics_hz` (200 Hz for both dogs; control at 50 Hz) |
| After a teleport | the policy restarts from its default standing pose |

## `go1_fast`, `go2_fast`: blind offroad, up to 2 m/s

Both started from `go1_bare` and were trained on (PPO, Isaac Lab 3.0 with Newton) with forward commands up to 2 m/s; the Go2
with its own body, masses and motor limits. Falls in a 20 s test of 2048 robots on the training terrain, which is
harder than the worlds here:

| | Go1 | Go2 |
|---|---|---|
| commands up to 1 m/s | 0.3 % | 0.7 % |
| commands of 1.5–2 m/s, all ground | 5.6 % | 11.4 % |
| commands of 1.5–2 m/s, the easiest third | 0.0 % | 0.2 % |

!!! warning "Full speed is for easy ground"
    At 1.5–2 m/s on the hardest training ground (level 9 of 9), every third to fourth robot falls. Lower `vx_max` in
    [specs.yaml](robots.md) if a dog falls in your world.

They run like the policies below.

## `go1_bare`, `go1_payload`: blind offroad Go1

Exported with LEAPP to ONNX and run by `isaac/leapp_policy.py` with onnxruntime on one CPU thread (0.1 ms per step).
The network input is 45 values (angular velocity, gravity direction, command, joint positions and velocities, last
action); the 10-step history lives inside the network. Its output matches the export's reference data to 5e-9 rad.

!!! note "Small commands"
    The policy stands still when the command is smaller than about 0.33 (m/s and rad/s combined). The app scales
    smaller non-zero commands up to 0.36 and keeps their direction, so the robot drives the same curve a bit faster
    (`MIN_COMMAND` in `isaac/quadruped_controller.py`). A real Go1 with this policy needs the same.

## `go2_offroad`: blind offroad Go2

![Go2 offroad policy in w3](../assets/gifs/go2_w3_follow_cam.gif){ width="400" } ![Isaac Lab evaluation](../assets/gifs/go2_isaaclab_play.gif){ width="400" }

*Left: deployed in the eval app on w3 (rocky foothills). Right: Isaac Lab evaluation on the hardest training terrain.*

Measured in Isaac Sim 6.2 on w3, w5 and w6 (velocity from ground-truth odometry, flat or sloped ground):

| Command | Result |
|---|---|
| forward 0.9 m/s | 0.93–0.95 m/s on all three worlds |
| turn 0.6 rad/s at 0.6 m/s | 0.58–0.60 rad/s |
| sideways 0.4 m/s | 0.29–0.35 m/s |
| reverse 0.3 m/s | 0.29–0.32 m/s (Nav2 never asks more than 0.35) |

Final training metrics: velocity tracking 90 % of the maximum reward, turn tracking 81 %, mean episode 980 of
1000 steps, curriculum terrain level 5.9 of 10, 4.7 % of episodes end with a body contact.

A **blind** policy: it only uses the robot's own state (48 values: base velocity, angular velocity, gravity
direction, velocity command, joint positions, joint velocities, last action), like the bundled flat policy. So it
deploys with the same runner and needs no height scanner. It was trained on terrain shaped like the eval worlds.
Their heightmaps have slopes of ~5° median, ~12° at the 95th percentile and up to ~18°, plus a few cm of
ground-cover bumps:

| Sub-terrain | Share | Range (curriculum: easy → hard) |
|---|---|---|
| waves (rolling hills) | 30 % | amplitude 2–25 cm, 2 waves per 8 m tile |
| random rough ground | 25 % | 1–6 cm noise |
| pyramid slope up | 20 % | 0–22° |
| pyramid slope down | 20 % | 0–22° |
| flat | 5 % | |

All randomizations of Isaac Lab's stock Go2 rough task are kept: ground friction, base mass and centre of mass,
external pushes, reset pose and joint angles, and observation noise. Commands cover the Nav2 limits used in the
eval (vx/vy ±1 m/s, wz ±1.5 rad/s).

| | |
|---|---|
| Framework | Isaac Lab 3.0 (Isaac Sim 6.2), container `nvcr.io/nvidia/isaac-lab:3.0.0` + MoviePy |
| Task | `AnyTraverse-Velocity-Offroad-Blind-Go2` (`training/go2_rough/go2_anytraverse/`) |
| Algorithm | RSL-RL PPO, actor/critic MLP 512-256-128 (ELU), 4096 envs × 24 steps per iteration |
| Physics | PhysX (kitless `ovphysx` for training, Isaac Sim PhysX for play and deployment), 200 Hz, control 50 Hz |
| Training time | 1500 iterations in 65 min on one RTX A4500 (≈ 2.6 s per iteration) |

### Retrain or fine-tune

```bash
training/go2_rough/train.sh train                                  # 1500 iterations, 4096 envs, headless
training/go2_rough/train.sh train --max_iterations 500 --num_envs 2048
training/go2_rough/train.sh play --checkpoint /workspace/isaaclab/logs/rsl_rl/go2_offroad_blind/<run>/model_1499.pt --video
python3 training/go2_rough/make_deploy_files.py training/go2_rough/logs/rsl_rl/go2_offroad_blind/<run>
```

`train.sh` builds the image on first use. Logs and checkpoints go to `training/go2_rough/logs/` (gitignored).
`play` exports `policy.pt` at startup and, with `--video`, records a clip and exits. Without `--video` it runs
until you stop the container. `make_deploy_files.py` then writes the three deployment files
and pins the new sha256 in `isaac/quadruped_controller.py`.

!!! question "PhysX or Newton?"
    `PHYSICS=newton_mjwarp training/go2_rough/train.sh train` trains on Newton (MuJoCo-Warp) instead of PhysX.
    On this machine Newton ran about 13 % faster per iteration (2.45 s vs 2.81 s over the first 15 iterations,
    4096 envs), so about 8 minutes saved on a full run. The shipped policy is trained on PhysX because the
    evaluation runs on Isaac Sim's PhysX: the same contact model in training and deployment means no
    sim-to-sim gap. A Newton-trained policy needs the same checks in Isaac Sim (forward, turn, sideways,
    reverse on w3, w5, w6) before you ship it.

!!! info "Why `env.yaml` isn't copied as is"
    Isaac Lab 3.0 exports a newer config format than Isaac Sim 6.2's runner reads. `make_deploy_files.py` starts
    from NVIDIA's bundled Go2 deployment config (same robot, gains and timing) and patches in the motor limits
    the policy was trained with. It stops if any other deployment value differs.

!!! warning "TorchScript and checksums"
    The runner only loads a TorchScript policy whose sha256 matches the one pinned in the code, because loading
    TorchScript can execute code. Commit the new weights and the code change together.
