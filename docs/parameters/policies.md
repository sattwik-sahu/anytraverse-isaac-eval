# Locomotion policies

Legged robots turn `/<robot>/cmd_vel` into joint targets with an RL policy, run by Isaac Sim 6.2's
`RobotPolicyRunner` inside the eval app (`isaac/quadruped_controller.py`). The robot's `policy:` key in
[specs.yaml](robots.md) chooses one:

| Key | Robot | Where the weights come from | Terrain it was trained on |
|---|---|---|---|
| `spot` | Spot | bundled with Isaac Sim (downloaded from NVIDIA's asset server, cached) | flat |
| `go2` | Go2 | bundled with Isaac Sim (same) | flat |
| `go2_offroad` | Go2 | **this repo**: `assets/policies/go2_offroad/` (Git LFS) | rolling offroad terrain, like the eval worlds |

The Go2 uses `go2_offroad`.

| Setting | Value |
|---|---|
| Command timeout | 0.5 s without `cmd_vel` → the command is zero (the robot stands) |
| Speed clip | `max_speed` from specs.yaml for vx/vy; ±2 rad/s for wz |
| Physics | the policy's training rate replaces `sim.physics_hz` (Spot 500 Hz, Go2 200 Hz; control at 50 Hz) |
| After a teleport | the policy restarts from its default standing pose |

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
