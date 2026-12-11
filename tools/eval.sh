#!/usr/bin/env bash
# `pixi run eval [--robot R --world W]`: source the freshly built workspace, then hand over to the orchestrator.
set -euo pipefail
. "${PIXI_PROJECT_ROOT}/ros2_ws/install/local_setup.bash"
exec ros2 run anytraverse_sim_eval eval "$@"
