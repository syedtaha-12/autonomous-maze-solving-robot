# Autonomous Maze-Solving Robot

This is my embedded C firmware for a Freescale/NXP HCS12 (MC9S12C32) robot that autonomously navigates and solves a physical line-following maze — exploring unknown branches, backtracking out of dead ends, and retracing the shortest learned path home once it reaches the destination.

## What it does

- **Line following** — reads five analog guider sensors (line, bow, port, mid, starboard) each control loop and steers to stay centered on the track.
- **Junction detection & exploration** — side sensors trigger once per junction (edge-triggered). Corners (one way on) are just followed; junctions (two or more exits) are recorded with the exits seen, the exits tried, and the one taken (left, then straight, then right).
- **Dead-end recovery** — a front-bumper hit U-turns the robot back to the last junction, where it takes the next untried exit. A junction whose exits all dead-end is dropped and the robot keeps backing out to the one before it (depth-first search, so nested dead ends work too).
- **Path retracing** — a rear-bumper signal marks the destination; the robot turns around and, at each junction still on record (newest first), takes the exit back toward where it originally came from. Dead-end branches are no longer on record by then, so it drives the solved path home.
- **Live status on the LCD** — battery voltage, compass heading (starts East), a blinking alive indicator, the current state name, and the number of junctions on record, updated every control loop.
- **Start/stop** — touch either bumper to start a fresh run from the start box; the robot stops when the front bumper hits the start box on the way home.

## Hardware target

- MCU: Freescale/NXP MC9S12C32 (HCS12 family)
- Platform: line-following/maze robot with LCD, motor drivers, and five analog guider sensors
- Toolchain: CodeWarrior for HC(S)12 (project files included: `.mcp`, `.prm`, simulator configs)

## Repo layout

```
Sources/            C source (main.c is the firmware entry point + state machine)
prm/                Linker parameter file (memory map)
cmd/                Simulator command scripts
*.ini / *.hwl        CodeWarrior/simulator target configuration
autonomous_maze_solving_robot.mcp   CodeWarrior project file
```

I've gitignored `bin/` (build output) and the CodeWarrior `_Data` cache folder — they get regenerated on build.

## Building

Open `autonomous_maze_solving_robot.mcp` in CodeWarrior for HC(S)12, select a build target (simulator or full-chip/hardware), and build. See `Sources/main.c` for my detailed header comment on the firmware's design and the hardware caveats I still need to retune on the physical robot.

## About

Written by Taha Hasan.
