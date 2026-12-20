#!/usr/bin/env bash
# `pixi run build` (second half): build the docker images (AnyTraverse, Nav2, Foxglove bridge) that are missing or
# whose sources in the containers submodule changed since they were built. `pixi run build-images --force` builds all
# three (e.g. with uncommitted changes). The Isaac Lab training image is NOT built here (training/go2_rough).
set -euo pipefail
cd "${PIXI_PROJECT_ROOT}"
repo=external/anytraverse-ros-containerized
declare -A IMAGE=([anytraverse]=anytraverse/perception:jazzy [navigation]=anytraverse/navigation:jazzy
                  [foxglove]=anytraverse/foxglove:jazzy)
declare -A SOURCES=([anytraverse]=src/perception/anytraverse_ros [navigation]="src/navigation docker/navigation"
                    [foxglove]="src/perception/anytraverse_ros docker/foxglove")
for svc in anytraverse navigation foxglove; do
    # shellcheck disable=SC2086
    source=$(git -C "$repo" ls-files -s ${SOURCES[$svc]} | sha1sum | cut -c1-12)
    built=$(docker image inspect -f '{{index .Config.Labels "anytraverse.source"}}' "${IMAGE[$svc]}" 2>/dev/null || echo none)
    if [[ "${1:-}" != "--force" && "$built" == "$source" ]]; then
        echo "docker image ${IMAGE[$svc]}: up to date"
        continue
    fi
    echo "building docker image ${IMAGE[$svc]} (first time: 20-40 min for all three)"
    # default builder: its cache has the layers and its images land in the local image store (a docker-container
    # builder selected with `docker buildx use` would start from an empty cache)
    BUILDX_BUILDER=default SOURCE=$source CONFIG_DIR=/dev/null INIT_PROMPT=- ROBOTS_DIR=/dev/null \
        docker compose -f docker/compose.sim.yaml build "$svc"
done
