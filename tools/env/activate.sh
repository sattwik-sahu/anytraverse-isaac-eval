# Sourced by pixi on activation: expose the host colcon workspace once it is built.
if [ -f "$PIXI_PROJECT_ROOT/ros2_ws/install/local_setup.sh" ]; then
  . "$PIXI_PROJECT_ROOT/ros2_ws/install/local_setup.sh"
fi
