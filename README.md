# Night Freight

[![ci](https://github.com/amerkhan-dev/NightFreight/actions/workflows/ci.yml/badge.svg)](https://github.com/amerkhan-dev/NightFreight/actions/workflows/ci.yml)

**Draw the line. The robot drives it.**

A robotics stealth game in C++17. Your mouse stroke becomes a real trajectory: a
differential-drive robot tracks it with limited grip and wheel torque while
sentries hunt it with D* Lite. Shaky lines are slow. Smooth lines win gold.

![Level 1 in 9.9 seconds, clip sped up](docs/gameplay.gif)

**[Play in the browser](https://amerkhan-dev.github.io/NightFreight/)**

| | |
|---|---|
| Replanning after a map change, 128 x 128 | **35 nodes**, against 1,755 for A* from scratch |
| Tracking error on moving belts, p95 | **0.11 m**, down from 4.51 m before the controller fix |
| Simulation | **120 Hz**, deterministic, with no graphics dependency |
| Path costs checked against A* | **400** randomised maps, exact match |

Reproduce the current figures with `./build/bench` and `./build/tests`.

## X-ray

Press T to see what the machines see: lidar returns, the pursuit point, each
sentry's path, and the D* Lite cost field of the nearest one.

![X-ray view](docs/xray.png)

```mermaid
flowchart LR
  A[Mouse stroke] --> B[Smooth and measure curvature]
  B --> C[Speed profile]
  C --> D[Pure pursuit]
  D --> E[Wheel limits]
  E --> F[Robot]
  G[Shutters and pallets] --> H[D* Lite repair]
  H --> I[Sentries]
  I -- line of sight --> F
```

## Build

    cmake -B build
    cmake --build build
    ./build/night_freight
    ctest --test-dir build

CMake downloads raylib 5.5. On Linux, install the X11 and OpenGL development
packages first. For the simulation, tests and tools only, add
`-DNF_BUILD_GAME=OFF`. `web/build.sh` makes the browser version.

## Controls

Drag to draw a route, click to let the autopilot route for you. Space or right
click drops a pallet. R retry, T X-ray, M mute, Esc menu.

## How it works

`src/core` is the whole simulation, with no graphics dependency. `src/game` is
input, drawing and sound. The game sends commands in and reads state out.

- **Route** (`route.cpp`): smooths the stroke, measures curvature, then sweeps
  forwards and backwards to get the fastest speed that respects grip,
  acceleration and braking. That is the line's colour.
- **Robot** (`robot.cpp`): pure pursuit steering with wheel acceleration limits.
  On a belt it steers into the drift, like a pilot in a crosswind.
- **Sentries** (`sentry.cpp`, `dstar_lite.cpp`): D* Lite repairs the old search
  when a shutter or pallet changes the map.
- **World** (`world.cpp`): fixed 120 Hz tick. Same commands, same run, bit for
  bit on the same build.

## Checks

- `tests`: compares D* Lite with a fresh A* search after every random map
  change, exactly, plus routing, control, level and determinism tests.
- `solve`: finishes every level using only orders a player can give.
- `trace`: records a run as CSV. `tools/plot_trace.py` draws it, along with a
  position estimate if the file has one.
- `bench`: D* Lite repair against A* from scratch. It leaves out D* Lite's first
  full search, and the gap is small on maps the size of the game's own.

## Bugs worth knowing about

- Belts could carry the robot off its line and pin it to a rack for good. It
  needed drift compensation, a way to rejoin the route, and no wheel scrub on
  light contact. `ordersFinishOnBelts` guards it.
- A pallet dropped behind the robot counted as an obstacle ahead and froze it.
- Clicking past a closed shutter did nothing. Routes are now planned as if
  shutters were open, and the robot waits at a closed one.

- D* Lite could report a path that wasn't the shortest after a guard was pushed
  off its own path. The first test never strayed from the path, so it missed it.
  `dstarSurvivesShoves` strays on purpose.
- On level 5, two guards could catch a player who hadn't moved yet.
- A save file with a negative time counted as a best run nobody could beat.

Font: Barlow Condensed, SIL Open Font License (`assets/OFL.txt`).
