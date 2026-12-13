#!/usr/bin/env bash
# `pixi run build` (second half): build the eval's docker images (AnyTraverse, Nav2, Foxglove bridge) that are
# missing. Already-built images are skipped; `pixi run build-images --force` rebuilds them (e.g. after the
# containers submodule changed). The Isaac Lab training image is NOT built here (training/go2_rough).
set -euo pipefail
cd "${PIXI_PROJECT_ROOT}"
declare -A IMAGE=([anytraverse]=anytraverse/perception:jazzy [navigation]=anytraverse/navigation:jazzy
                  [foxglove]=anytraverse/foxglove:jazzy)
todo=()
for svc in anytraverse navigation foxglove; do
    if [[ "${1:-}" == "--force" ]] || ! docker image inspect "${IMAGE[$svc]}" >/dev/null 2>&1; then
        todo+=("$svc")
    else
        echo "docker image ${IMAGE[$svc]}: already built (pixi run build-images --force to rebuild)"
    fi
done
[[ ${#todo[@]} -eq 0 ]] && exit 0
echo "building docker images: ${todo[*]} (first time: 20-40 min)"
# default builder: its cache has the layers and its images land in the local image store (a docker-container
# builder selected with `docker buildx use` would start from an empty cache)
BUILDX_BUILDER=default CONFIG_DIR=/dev/null INIT_PROMPT=- ROBOTS_DIR=/dev/null \
    docker compose -f docker/compose.sim.yaml build "${todo[@]}"
