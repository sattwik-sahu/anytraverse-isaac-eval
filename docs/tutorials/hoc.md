# Answer operator calls (HOC)

AnyTraverse scores every pixel of the onboard camera against its **preferences**, a list of
`<what>: <weight>` pairs, with weights from -1 (avoid) to 1 (drive on). It starts from the world's
[init prompt](prompts.md). When the region in front of the robot doesn't match anything it knows, it stops trusting
itself and raises a **human operator call** (`hoc_req` in `/state`). The robot then slows or stops until you answer.

## The HOC panel

![HOC panel](../assets/foxglove/hoc-panel.png){ width="420" }
*The HOC panel after sending `sand: 1; gravel: 1` during an `UNKNOWN_SCENE` call (rendered outside Foxglove).*

| Part | What it does |
|---|---|
| Status | **red `HOC REQUIRED (<state>)`: AnyTraverse asks for help**. `UNKNOWN_SCENE` = the scene is new and nothing like it is in the history; `UNKNOWN_OBJECT` = the area in front is too uncertain. Green `OK` = no help needed. Grey = no `/state` received yet. |
| Text box | your preferences, e.g. `sand: 1; gravel: 0.5; bush: -1` |
| **Send HOC** | calls `/human_call` with your text; the new terms are added to AnyTraverse's preferences |
| **OK** | calls `/human_call` with `ok`: "what you have is fine, carry on" |
| Reply | AnyTraverse's answer and its current preferences |

Every call is also published on `/human_call/log`, so the bag and the run record contain exactly what you sent
and when.

## How to answer

1. Look at the **onboard camera** with the traversability overlay, and at the follow camera for context.
2. Name what is in front of the robot that matters: the surface it should drive on, and obstacles to avoid.
3. Use plain nouns the model knows: `gravel`, `sand`, `dry grass`, `mud`, `snow`, `rock`, `bush`, `log`.

```text
sand: 1; gravel: 1          # this is fine to drive on
bush: -1; log: -1           # avoid these
ok                          # (OK button) current preferences are right
```

!!! tip "Answer the same way every time"
    The study compares HOC counts between laps and robots. Give the answer you think is right and keep the same
    wording for the same situation. Don't give extra hints that you wouldn't give a real robot.

!!! warning "Don't drive the robot yourself"
    The layout has a teleop panel for debugging. Using it during a run invalidates the lap.

## Why lap 2 should ask less

Between laps the robot is teleported back, but AnyTraverse is **not** restarted. It keeps the scenes and answers it
has seen (scene history), so for the same places it should reuse your earlier answers. The run record counts
`hoc_requests` per lap.
