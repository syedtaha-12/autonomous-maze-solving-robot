# Learning this project

A guided tour of the firmware, from the hardware up. Read the files in this order: each one only uses the ones before it, so you never meet something that hasn't been explained yet. This is also the order the project handout (section 4) suggests building it in.

```
main.c ──► robot.c ──► nav.c        (maze logic, no hardware)
              │
              ├──► guider.c ──► lcd.c ──► timing.c
              └──► motors.c
```

Have the two handouts open while you read: `coe538_project.pdf` (the challenge and the maze) and `Guider (2).pdf` (the sensors and the A/D converter).

---

## 1. `timing.c` — waiting, and the timer interrupt

**What it does:** `del_50us(n)` wastes about n × 50 µs by counting. `TOF_ISR` runs automatically every time the hardware timer wraps around and counts those wraps in `TOF_COUNTER`.

**Concepts:**
- **Busy-waiting vs. interrupts.** While `del_50us` runs, the CPU does nothing else. The timer keeps counting in hardware regardless.
- **`volatile`.** Without it, the compiler may delete an "empty" loop or cache a variable that an interrupt changes.
- **Interrupt service routines.** `interrupt VectorNumber_Vtimovf` puts the function's address in the vector table, and the ISR must clear its flag (`TFLG2 = 0x80`) or it fires again immediately.

**Try:** work out how long `del_50us(6000)` is meant to be (300 ms). Why might it not be exactly that on the robot?

## 2. `lcd.c` — talking to the display

**What it does:** sends commands and characters to the 20×2 LCD, and turns numbers into text.

**Concepts:**
- **Control lines.** RS chooses command vs. character, and the LCD reads the data when E falls from high to low (`dataMov`).
- **4-bit mode.** Each byte goes as two halves on the top four data lines.
- **DDRAM addresses.** Row 1 is 0–19, row 2 is 64–83, and `0x80 | address` moves the cursor (`LCD_POS_CRSR`). This is why `robot.c` writes `0xC7` to reach row 2, column 7.
- **Binary → decimal text.** `int2BCD` uses `% 10` and `/ 10` to peel off digits. `BCD2ASC` adds `0x30` to make ASCII and blanks leading zeros.

**Try:** what does `BIN2ASC(0xCA, ...)` produce? Where do the two characters come from in `HEX_TABLE`?

## 3. `guider.c` — the line sensors

**What it does:** reads the five light sensors through the A/D converter.

```
            A            A = bow (front)       sensor numbers on the mux:
         B  C  D         B = port, C = mid,    0 = E-F line, 1 = A, 2 = B,
           E-F           D = starboard         3 = C, 4 = D
```

**Concepts:**
- **One A/D input, five sensors.** PORTA bits 2–4 pick a sensor (its LED and its signal) on a multiplexer. Changing them must not disturb bits 0–1 (the motors), which is why `SELECT_SENSOR` masks with `0xE3`.
- **Settling time.** The light sensors are slow to darken, hence the ~20 ms wait before each conversion.
- **A/D registers.** You start a conversion by writing `ATDCTL5`, wait for the SCF bit in `ATDSTAT0`, then read `ATDDRxL`. Averaging four results reduces noise.
- **Calibration.** `SEES_LINE(reading, variance, base)` answers "is this reading close enough to the line reading?" It adds in 16-bit so `0xF0 + 0x30` doesn't wrap around to `0x20`.

**Try:** call `DISPLAY_SENSORS()` instead of `UPDT_DISPL()` in `main.c`'s loop and do the guider handout's finger test. Which way do the numbers move?

## 4. `motors.c` — moving

**What it does:** sets each motor's direction (PORTA bits 0–1) and switches them on or off (PTT bits 4–5).

**Concepts:**
- **Pivoting.** One motor forward and one in reverse turns the robot on the spot. Port forward + starboard reverse = clockwise = right.
- **Read-modify-write.** `|=` sets bits and `&= ~` clears bits without touching the rest of the port.

**Try:** without looking, write the bit values for "reverse in a straight line". Check against `INIT_REV`.

## 5. `nav.c` — the maze-solving brain

**What it does:** decides which way to go at every junction, remembers the maze, and plans the way home. It never touches hardware, so you can run it on your PC (see "Running the tests" below).

**Concepts:**
- **Directions as numbers.** STRAIGHT 0, RIGHT 1, BACK 2, LEFT 3, and headings N 0, E 1, S 2, W 3 (both clockwise). So "new heading = (heading + turn) & 3". This replaces the handout's 4×3 lookup table with one line of arithmetic.
- **Sets as bit masks.** `EXIT_BIT(t)` is `1 << t`, so "left and straight" is `0x08 | 0x01`.
- **Depth-first search with a stack.** `MAZE_COUNT` is the stack height. Exploring pushes a junction, and a junction whose exits all fail is popped.
- **The return-turn formula.** If you came back into a junction along exit `c`, you're facing `c + 2`. To leave by exit `t` you turn `(t − c + 2) & 3`. The handout's own example, as worked in `unit_tests()` in `tests/nav_sim.c`: at junction 1, East (straight) was wrong; coming back facing West, going South needs a **left** turn.
- **`MAZE_SOLUTION[]`** is the handout's "Maze Solution list": the compass direction taken at each junction.

**Try:** before running the tests, trace the figure 1 maze by hand with the left → straight → right rule. Write down each junction, the turn, and where the robot hits a block. Then run the tests and compare with the printed trace.

## 6. `robot.c` — putting it together

**What it does:** the state machine that runs everything. Each pass of the main loop runs one state's handler.

```
ALL_STOP --touch a bumper--> START --release--> FWD (explore)
FWD/BACKTRACK/RETRACE: follow the line, handle junctions and bumpers
LEFT_TRN/RIGHT_TRN:    pivot until the bow sensor finds the line
LEFT_ALIGN/RIGHT_ALIGN: one-pass nudge back onto the line
```

**Concepts:**
- **State machines.** `CRNT_STATE` remembers what the robot is doing between loop passes, and `DISPATCHER` is a `switch`.
- **Edge triggering.** `SIDE_ARMED` makes one junction produce one event, which fixes the handout's "galloping state" problem (section 8).
- **Translating between layers.** `VISIBLE_EXITS` turns sensor readings into nav's exit sets, and `EXECUTE_TURN` turns nav's answer into motor commands.
- **`static`.** Functions and variables marked `static` are private to this file, the C answer to the handout's warning about name clashes.

**Try:** follow one junction from start to finish. `DRIVE_ST` sees an outrigger, then `VISIBLE_EXITS`, the creep and the re-sample, `NAV_ON_JUNCTION`, `EXECUTE_TURN`, `TURN_ST` waits for the bow sensor, and finally `RESUME_DRIVE`.

## 7. `main.c` — startup and the loop

Initialization in order, then `for (;;) { read sensors; update display; run one state; }`. The handout asks for exactly this shape (section 5).

---

## Running the tests

`tests/nav_sim.c` drives `nav.c` through eight simulated mazes, including the handout's figure 1, and prints every decision. From the repo root, in PowerShell (needs gcc):

```powershell
.\tests\run_tests.ps1
```

## Exercises

1. **Change the exploration order.** In `NAV_NEXT_EXIT`, try right → straight → left. Predict which junctions in figure 1 now get it right first time, then run the tests.
2. **Draw your own maze.** Copy one of the `new_maze(...)` blocks in `nav_sim.c` and lay out a different maze with `path(x, y, direction, length)`. Directions: 0 = N, 1 = E, 2 = S, 3 = W.
3. **Break it on purpose.** Change `TURN_BACK + 4` to `+ 4` in `NAV_TURN_FROM_RETURN`. Which tests fail, and why?
4. **Add a readout.** Show the last junction's chosen direction (from `MAZE_SOLUTION`) on the LCD in `UPDT_DISPL`.

## Building for the robot

The CodeWarrior project file (`autonomous_maze_solving_robot.mcp`) is binary and has to be updated in the IDE once. Open the project, right-click the **Sources** group, choose **Add Files**, and add `timing.c`, `lcd.c`, `guider.c`, `motors.c`, `nav.c` and `robot.c`. Then build as usual.
