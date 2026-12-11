#!/usr/bin/env bash
# Run an Isaac Sim 6.2 python script with the ROS 2 bridge speaking Zenoh.
#
# Why: Isaac Sim ships its own Jazzy libs (exts/isaacsim.ros2.core/jazzy/lib) but no rmw_zenoh. Putting the whole
# pixi env on LD_LIBRARY_PATH breaks Isaac's python (conda libpython/zlib shadowing). So we build a tiny "shim"
# ament prefix holding ONLY librmw_zenoh_cpp + its two libs Isaac lacks, and start Isaac from a clean env.
#
# Usage (inside pixi env):  tools/run_isaac.sh <script.py> [args...]
set -euo pipefail
: "${CONDA_PREFIX:?run inside the pixi env (pixi run ...)}"
ISAAC="$(readlink -f "${isaac_sim_package_path:-$HOME/isaacsim}")"
SHIM="${PIXI_PROJECT_ROOT}/.pixi/isaac-rmw-zenoh"

if [[ ! -f "$SHIM/share/ament_index/resource_index/packages/rmw_zenoh_cpp" ]]; then
  rm -rf "$SHIM"
  mkdir -p "$SHIM/lib" "$SHIM/share/ament_index/resource_index/packages"
  for l in librmw_zenoh_cpp.so libzenohc.so libtracetools.so; do ln -sf "$CONDA_PREFIX/lib/$l" "$SHIM/lib/$l"; done
  ln -sfn "$CONDA_PREFIX/share/rmw_zenoh_cpp" "$SHIM/share/rmw_zenoh_cpp"
  touch "$SHIM/share/ament_index/resource_index/packages/rmw_zenoh_cpp"
fi

exec env -i HOME="$HOME" USER="${USER:-}" PATH=/usr/local/bin:/usr/bin:/bin \
  ${DISPLAY:+DISPLAY="$DISPLAY"} ${XAUTHORITY:+XAUTHORITY="$XAUTHORITY"} \
  ROS_DISTRO=jazzy ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" RMW_IMPLEMENTATION=rmw_zenoh_cpp \
  ${ZENOH_CONFIG_OVERRIDE:+ZENOH_CONFIG_OVERRIDE="$ZENOH_CONFIG_OVERRIDE"} \
  AMENT_PREFIX_PATH="$SHIM" \
  LD_LIBRARY_PATH="$ISAAC/exts/isaacsim.ros2.core/jazzy/lib:$SHIM/lib" \
  "$ISAAC/python.sh" "$@"
