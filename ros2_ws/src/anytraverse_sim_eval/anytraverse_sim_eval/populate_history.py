"""Populate History and Re-run: start -> goal, N times. How many operator calls does AnyTraverse's memory save?

A lap: wait prestart_wait_s, NavigateToPose(goal), monitor (goal reached / timeout / stuck / flipped), then
cancel, stop, teleport to start, clear both costmaps. AnyTraverse is never restarted between laps, so its scene history
carries over.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

from action_msgs.msg import GoalStatus

from .experiment import Experiment
from .session import log

NAV2_RETRY_S = 2.0  # sim seconds between a failed NavigateToPose and the next attempt


@dataclass
class Lap:
    """Result of one start -> goal attempt."""

    index: int
    result: str = "running"         # success | timeout | stuck | flipped | aborted
    sim_time_s: float = 0.0
    wall_time_s: float = 0.0
    path_length_m: float = 0.0
    final_goal_dist_m: float = float("nan")
    hoc_requests: int = 0           # rising edges of AnyTraverse State.status.hoc_req
    human_calls: list[dict] = field(default_factory=list)   # prompts sent from the Foxglove HOC panel
    nav2_goal_retries: int = 0
    teleop_takeovers: int = 0       # times the operator drove the robot by hand (Foxglove Teleop)
    teleop_time_s: float = 0.0


class PopulateHistory(Experiment):
    """`protocol.laps` laps of one grid cell."""

    name = "populate_history"
    title = "Populate History and Re-run"
    description = ("Drive the same route twice. Lap 1 fills AnyTraverse's memory with your answers; "
                   "lap 2 shows how many operator calls that memory saves.")

    def run_trials(self) -> None:
        self.goal = self.session.world.point(self.cell.goal)
        for i in range(1, int(self.p.protocol["laps"]) + 1):
            try:
                self.run_lap(i)
            finally:
                if self.results and self.results[-1]["result"] == "running":
                    self.results[-1]["result"] = "aborted"
            self.reset()

    def run_lap(self, i: int) -> None:
        ev = self.session.ros
        pr = self.p.protocol
        lap = Lap(index=i)
        self.results.append(vars(lap))     # filled in place: an aborted run keeps what it has
        log(f"lap {i}: waiting {pr['prestart_wait_s']} s before start")
        ev.sleep_sim(float(pr["prestart_wait_s"]))
        with ev.lock:
            hoc0, calls0 = ev.hoc_edges, len(ev.human_calls)
            takeovers0, teleop0 = ev.teleop_takeovers, ev.teleop_time
        ev.event("lap_start", lap=i, start=self.cell.start, goal=self.cell.goal)
        log(f"lap {i}: navigating {self.cell.start} -> {self.cell.goal}")
        handle, result = ev.send_goal(self.goal)
        t0, w0 = ev.now(), time.time()
        last = ev.pose()
        anchor, anchor_t, hoc_pause = (last[0], last[1]), t0, 0.0
        prev_t, retry_at = t0, None
        while True:
            time.sleep(0.2)
            ev.check_alive()
            now, pose = ev.now(), ev.pose()
            if pose is None:
                continue
            lap.path_length_m += math.hypot(pose[0] - last[0], pose[1] - last[1])
            last = pose
            dist = math.hypot(self.goal.x - pose[0], self.goal.y - pose[1])
            with ev.lock:
                waiting_for_human = ev.hoc_req
            if waiting_for_human:          # stopped by the HOC gate: not "stuck"
                hoc_pause += now - prev_t
            prev_t = now
            if dist <= float(pr["goal_tolerance_m"]):
                lap.result = "success"
            elif now - t0 > float(pr["lap_timeout_s"]):
                lap.result = "timeout"
            elif max(abs(pose[2]), abs(pose[3])) > math.radians(float(pr["flip_angle_deg"])):
                lap.result = "flipped"
            elif math.hypot(pose[0] - anchor[0], pose[1] - anchor[1]) > float(pr["stuck_radius_m"]):
                anchor, anchor_t, hoc_pause = (pose[0], pose[1]), now, 0.0
            elif now - anchor_t - hoc_pause > float(pr["stuck_timeout_s"]):
                lap.result = "stuck"
            if lap.result != "running":
                break
            if result.done() and result.result().status != GoalStatus.STATUS_SUCCEEDED:
                # Nav2 gave up (planner "start occupied", progress checker, ...): ask again after a short pause,
                # the semantic tiles around the robot may decay or the operator may change preferences meanwhile
                if retry_at is None:
                    retry_at = now + NAV2_RETRY_S
                elif now >= retry_at:
                    lap.nav2_goal_retries += 1
                    ev.event("nav2_retry", lap=i, status=int(result.result().status))
                    handle, result = ev.send_goal(self.goal)
                    retry_at = None
        lap.sim_time_s, lap.wall_time_s = round(ev.now() - t0, 2), round(time.time() - w0, 2)
        lap.final_goal_dist_m = round(dist, 2)
        lap.path_length_m = round(lap.path_length_m, 2)
        with ev.lock:
            lap.hoc_requests = ev.hoc_edges - hoc0
            lap.human_calls = ev.human_calls[calls0:]
            lap.teleop_takeovers = ev.teleop_takeovers - takeovers0
            lap.teleop_time_s = round(ev.teleop_time - teleop0, 2)
        if not result.done():
            handle.cancel_goal_async()
        ev.stop_robot()
        ev.event("lap_end", **{k: v for k, v in vars(lap).items() if k != "human_calls"})
        log(f"lap {i}: {lap.result.upper()} in {lap.sim_time_s:.0f} s sim, {lap.path_length_m:.0f} m, "
            f"{lap.hoc_requests} HOC requests, {lap.teleop_takeovers} teleop takeovers ({lap.teleop_time_s:.0f} s)")

    def reset(self) -> None:
        """Teleport back to start and forget the costmaps; the simulation and the stack keep running."""
        s = self.session
        s.sim.reset_robot(s.robot, s.world, s.start)
        s.ros.stop_robot(0.5)
        s.ros.clear_costmaps()
        s.ros.event("reset", to=self.cell.start)
