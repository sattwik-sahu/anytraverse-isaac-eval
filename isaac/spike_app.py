"""Phase-0 spike: headless Isaac Sim + ROS 2 bridge + sim_control + /clock. Not used in production."""
import sys
import time

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402

for ext in ("isaacsim.ros2.bridge", "isaacsim.ros2.sim_control"):
    print(f"[spike] enable {ext}: {app_utils.enable_extension(ext)}", flush=True)
app.update()

import omni.graph.core as og  # noqa: E402
import omni.timeline  # noqa: E402

og.Controller.edit(
    {"graph_path": "/ROS2Clock", "evaluator_name": "execution"},
    {
        og.Controller.Keys.CREATE_NODES: [
            ("Tick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ],
        og.Controller.Keys.CONNECT: [
            ("Tick.outputs:tick", "Clock.inputs:execIn"),
            ("SimTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
            ("Context.outputs:context", "Clock.inputs:context"),
        ],
    },
)
omni.timeline.get_timeline_interface().play()
t0, n = time.time(), 0
while app.is_running():
    app.update()
    n += 1
    if n % 300 == 0:
        print(f"[spike] {n} frames, {n / (time.time() - t0):.1f} fps", flush=True)
app.close()
