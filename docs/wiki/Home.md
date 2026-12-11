# AnyTraverse × Isaac Sim evaluation

Evaluate AnyTraverse (VLM traversability + human operator calls (HOC) + scene history) in 6 offroad worlds with
6 robots (Jackal, Husky, Warthog, Scout Mini, Spot, Go2). Each experiment drives a robot from a start to a goal N
times (default 2). Between laps the robot is teleported back and the costmaps are cleared. AnyTraverse keeps its
history, so HOCs should drop in later laps.

* [[Setup]]: one-time machine setup
* [[Running an evaluation]]: `pixi run eval`, the grid, Foxglove, the HOC panel
* [[Data format]]: rosbags, run metadata, what to send to the maintainer
* [[Adding a robot or world]]
* [[Troubleshooting]]
* Design: `docs/PRD.md` in the repo
