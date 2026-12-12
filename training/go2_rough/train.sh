#!/usr/bin/env bash
# Train / play / export the blind offroad Go2 policy, headless, in the Isaac Lab 3.0 container (Isaac Sim 6.2).
#
#   training/go2_rough/train.sh train [extra train.py args]     # e.g. --max_iterations 1500 --num_envs 4096
#   training/go2_rough/train.sh play  [extra play.py args]      # exports policy + records a video
#   PHYSICS=newton_mjwarp training/go2_rough/train.sh train ...   # other physics backend (default physx)
#
# Logs/checkpoints: training/go2_rough/logs/ (gitignored). Deployable files are copied by hand to
# assets/policies/go2_offroad/ (LFS). Needs Docker + NVIDIA container toolkit; ~10 GB VRAM at 4096 envs.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
IMAGE="${ISAACLAB_IMAGE:-anytraverse/isaaclab-train:3.0.0}"
TASK=AnyTraverse-Velocity-Offroad-Blind-Go2
mode="${1:-train}"; shift || true
mkdir -p "$HERE/logs"
docker image inspect "$IMAGE" >/dev/null 2>&1 || docker build -t "$IMAGE" "$HERE"
case "$mode" in
  # train: kitless PhysX (ovphysx), fastest. play: Kit + Isaac Sim PhysX (needed for --video; same engine as deployment)
  train) entry=/opt/isaaclab-venv/bin/python
         cmd=(scripts/reinforcement_learning/train.py --rl_library rsl_rl --task "$TASK" physics=${PHYSICS:-physx} "$@") ;;
  play)  entry=/workspace/isaaclab/isaaclab.sh
         cmd=(-p scripts/reinforcement_learning/play.py --rl_library rsl_rl --task "$TASK-Play" physics=${PHYSICS:-physx} "$@") ;;
  *) echo "usage: $0 train|play [args]"; exit 2 ;;
esac
exec docker run --rm --gpus all \
  -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -e OMNI_KIT_ALLOW_ROOT=1 \
  -v "$HERE/go2_anytraverse:/workspace/isaaclab/source/isaaclab_tasks/isaaclab_tasks/core/velocity/config/go2_anytraverse:ro" \
  -v "$HERE/logs:/workspace/isaaclab/logs" \
  -v isaaclab-cache-kit:/isaac-sim/kit/cache \
  -v isaaclab-cache-ov:/root/.cache/ov \
  -v isaaclab-cache-nv:/root/.nv/ComputeCache \
  -w /workspace/isaaclab --entrypoint "$entry" \
  "$IMAGE" "${cmd[@]}"
