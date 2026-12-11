# Running an evaluation

```bash
pixi run eval                                   # grid
pixi run eval -- --robot jackal --world w5_scrubland_windy   # skip the grid
```

1. **Grid**: rows are robots, columns are worlds. A green ■ is a cell you completed, □ is one you haven't. Click
   a cell; the confirm line appears below the grid; press `y` to start (`n`/Esc cancels, `q` quits).
2. **Bring-up** (automatic, a few minutes): Zenoh router, headless Isaac Sim, AnyTraverse + Nav2 + Foxglove
   bridge containers, the world, the robot, the TF/robot-description helpers.
3. **Foxglove**: the terminal prints
   * the connection: open https://app.foxglove.dev (or the desktop app) → *Open connection* → *Foxglove WebSocket* → `ws://localhost:8765`
   * the **absolute path of the layout** to import (*Layout → Import from file*): `…/config/sim/<robot>/foxglove_layout.json`
   * the HOC panel extension `foxglove/anytraverse-hoc-panel.foxe` to install once: drag it onto the window. If the
     web app refuses local extensions, use the desktop app.
   Press Enter in the terminal to start recording and the laps.
4. **Laps**: each lap waits `prestart_wait_s`, then Nav2 drives to the goal. When AnyTraverse asks for help, the
   HOC panel turns red. Type preferences (e.g. `dirt: 1; bush: -0.5`) and press **Send HOC**, or press **OK** to
   accept the current preferences. A lap ends on goal reached, timeout, stuck (no progress, HOC waits excluded),
   or flip. The robot is then teleported back and the costmaps cleared, without restarting anything.
5. **End**: the bag is in `data/bags/<you>__<world>__<robot>__<time>/`, the record in `data/runs/<same>.json`;
   everything is torn down and you are back at the grid. Ctrl+C at any time tears down cleanly (run = aborted).

Commit and push your `data/runs/*.json` and `data/index.json`. **Never commit bags.** The maintainer collects them.
