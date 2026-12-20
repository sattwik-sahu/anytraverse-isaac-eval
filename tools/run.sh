#!/usr/bin/env bash
# `pixi run sim` / `pixi run eval`: tools/run.sh <sim|eval> [args]. Builds nothing: `pixi run build` does that, once.
set -eo pipefail
setup="${PIXI_PROJECT_ROOT}/ros2_ws/install/local_setup.bash"
if [[ ! -f "$setup" ]]; then
    echo "Not built yet: run \`pixi run build\` once, then \`pixi run $1\`." >&2
    exit 1
fi
. "$setup"        # colcon's setup scripts read unset variables: no `set -u` here
exec ros2 run anytraverse_sim_eval "$@"
