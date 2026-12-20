# Answer operator calls (HOC)

AnyTraverse scores the camera image against its **preferences**: `<what>: <weight>` pairs from -1 (avoid) to
1 (drive on), starting from the world's [init prompt](prompts.md). When the scene ahead is unfamiliar, it raises a
**human operator call** and the robot slows or stops until you answer.

## The HOC panel

![HOC panel](../assets/foxglove/hoc-panel.png){ width="420" }

*The HOC panel after sending `sand: 1; gravel: 1` during an `UNKNOWN_SCENE` call (rendered outside Foxglove).*

| Part | What it does |
|---|---|
| Status | **red = AnyTraverse asks for help**: `UNKNOWN_SCENE` (nothing like it in the history) or `UNKNOWN_OBJECT` (area ahead too uncertain). Green = fine. Grey = no `/state` yet. |
| Text box | your preferences, e.g. `sand: 1; gravel: 0.5; bush: -1` |
| **Send HOC** | adds your terms to AnyTraverse's preferences (`/human_call`) |
| **OK** | "current preferences are fine, carry on" |
| Reply | AnyTraverse's answer and its current preferences |

Every call is logged on `/human_call/log`, so the bag and run record keep what you sent and when.

## How to answer

1. Look at the onboard camera (with the overlay) and the follow camera.
2. Name the surface to drive on and the obstacles to avoid, in plain nouns: `gravel`, `sand`, `dry grass`, `mud`,
   `snow`, `rock`, `bush`, `log`.

```text
sand: 1; gravel: 1          # this is fine to drive on
bush: -1; log: -1           # avoid these
ok                          # (OK button) current preferences are right
```

!!! tip "Answer the same way every time"
    The study compares HOC counts. Same situation, same wording; no hints you wouldn't give a real robot.

## Take over by hand

Prompts first. If the robot still heads for danger (a ditch, a drop) or stays stopped after your answers, drive it
yourself with the layout's **Teleop** panel:

1. **Hold** a button. Your command overrules AnyTraverse and Nav2, also during an operator call.
2. Drive to a safe spot that points the robot past the danger.
3. Let go. After 1 s without a command the robot drives on by itself.

Keep it short. The run record counts every takeover and its duration (`teleop_takeovers`, `teleop_time_s`).

!!! warning "Ditches look smaller than they are"
    The camera and lidar see a ditch's far wall; its near edge is hidden. The costmap then puts the ditch too far away
    and too narrow. Take over early.

## Why lap 2 should ask less

AnyTraverse isn't restarted between laps: it reuses your earlier answers for places it has seen. The run record
counts `hoc_requests` per lap.
