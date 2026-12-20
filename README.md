# SmartEV – Smart Electric Vehicle Controller (Wipro team project)

A simulated electric-vehicle control unit written in C11 for Linux. A controller
process and a forked sensor-simulator process exchange CAN-style frames over
pipes, one simulated second per tick, for a 70-second drive. Around that core,
the project adds navigation, vehicle-to-vehicle messaging over UDP, thermal
management, diagnostics (DTCs and OBD-II), and a browser dashboard that shows
the running simulation live.

## Problem statement

Build the software for a smart EV that, during a scripted 70 s drive:

- follows driver speed requests with a PID speed controller and PWM motor drive;
- manages the battery (coulomb counting, low-battery speed limit, regenerative braking);
- fuses LiDAR and camera readings and brakes automatically when time-to-collision is below 2 s;
- defends the CAN bus against unknown IDs, wrong lengths, bad checksums and flooding;
- plans a route with A* on an 8×8 grid and re-plans when a road is closed;
- logs GPS positions, reacts to V2V brake warnings, manages coolant and battery temperature;
- stores diagnostic trouble codes and answers OBD-II requests.

## Team responsibilities

| Person | Area | Main files |
|---|---|---|
| **Person A** – Core Vehicle Controller | Controller and sensor simulator (`fork`, pipes), CAN frames with XOR checksum, CAN security and flood detection, function-pointer dispatch table, cooperative scheduler, state machine with safety-priority arbitration, PID speed control and PWM, motor model, battery management and regenerative braking, LiDAR/camera fusion and TTC auto-brake, media behaviour | `src/*.c`, `include/*.h`, `tests/test_*.c` (Person A), `tests/e2e.sh` |
| **Person B** – Navigation, Communication and Diagnostics | A* navigation and road-closure re-planning, GPS logging, UDP V2V with a simulated neighbouring vehicle, thermal management and battery over-temperature fault, DTC linked lists, OBD-II service, JSONL telemetry, browser dashboard | `src/personb/`, `dashboard/`, `tests/test_navigation.c`, `tests/test_diagnostics.c`, `tests/test_personb_integration.c`, `tests/e2e_integrated.sh` |

Person B's code plugs into Person A's controller only through the integration
contract in `include/integration.h` (`personb_init` / `personb_shutdown`): it
registers its CAN handlers and scheduler tasks, and it acts on the vehicle only
through the `vehicle_*` API in `include/vehicle.h`.

## Features

**Core controller (Person A)**
- Controller process forks a sensor simulator; the two run in lock-step over two pipes (SYNC → frames → TICK_END).
- 12-byte CAN frames, XOR checksum over ID, length and data bytes.
- Security checks: malformed length, checksum, unknown ID, expected length, and flood detection (more than 5 frames of one ID in a tick drops them all).
- Function-pointer handler table and a cooperative scheduler table.
- State machine CRUISE / SLOW / BRAKE / STOPPED. Priority: battery fault > obstacle > V2V > low battery > driver.
- PID speed control (Kp 4, Ki 1, Kd 0.5) driving a PWM duty cycle, simple motor model with friction brakes.
- Battery: 50 Ah, 100 A while driving, 0.5556 % per tick; below 20 % the speed is limited to 30 km/h; regeneration +0.02 % per km/h lost while braking (state BRAKE); at 0 % charge the car is braked to a stop and held.
- Obstacle: inverse-variance fusion (LiDAR 18.0 m + camera 19.0 m → 18.20 m), TTC 1.82 s < 2.0 s → automatic braking, music muted while the car is braking (it comes back once the car stands).
- Dashboard line every 5 s and bit-flag warnings.

**Navigation, communication and diagnostics (Person B)**
- A* (Manhattan heuristic, 4-directional moves) on the 8×8 grid from (0,0) to (7,7); one cell every 5 s while the car moves.
- Road closure at (4,7) via CAN 0x160 at t = 25 s → route recalculated from the current cell.
- `gps.csv` every 5 s: `latitude = 12.9340 + 0.0005·row`, `longitude = 77.5340 + 0.0005·column`.
- UDP V2V on 127.0.0.1: listener on port 5005, neighbouring vehicle (a forked process, lock-stepped over a pipe) on 5006. A `BRAKE` warning at t = 35 s limits the speed to 20 km/h for exactly 5 s (t = 35..39); unrelated messages at 12 s and 33 s are ignored. The car broadcasts its own BRAKE warning when it starts safety braking.
- Thermal: cooling fan ON at coolant ≥ 90 °C, OFF at ≤ 80 °C (on at 45 s, off at 50 s). Battery above 60 °C (65 °C at 55 s) → battery fault and controlled stop, DTC P0A7E; at ≤ 60 °C (40 °C at 65 s) the fault clears and the car resumes unless an obstacle hold is still active.
- DTCs stored in a singly linked list (code, description, first/last time, count, status); OBD-II Mode 04 moves them to a second "cleared" list kept as history. Written to `dtc_report.txt` at the end.
- OBD-II on CAN 0x7DF/0x7E8 at t = 60 s: PID 0x0D speed, 0x05 coolant, 0x5B battery charge, Mode 03 stored DTCs (multi-frame ISO-TP). Mode 04 clear is refused at 61 s (battery still 65 °C, NRC 0x22) and accepted at 65 s. Every request, response frame and decoded value is printed.
- Optional JSON Lines telemetry (`--telemetry FILE`) for the dashboard; the terminal output is identical with or without it.

**Browser dashboard**
- Flask backend that starts `build/smartev`, streams its telemetry with Server-Sent Events, and supports Start, Pause/Resume (SIGSTOP/SIGCONT on the process group), Reset and one-simulation-at-a-time.
- Live speed gauge, PWM and brake, battery and temperature charts (Chart.js, bundled locally), 8×8 navigation grid with initial and re-planned routes, safety panel (LiDAR, camera, fused distance, TTC, V2V, CAN counters), DTC table, OBD-II responses, GPS log, event log, and alerts for BRAKE, STOPPED, battery fault and thermal fault.
- **Verify** button: checks the finished run's telemetry against the program's own terminal log, `gps.csv` and `dtc_report.txt`.

## Architecture

```
            +-------------------------- build/smartev (controller process) -------------------------+
 sensor     |  scheduler, every tick:                                                                |
 simulator  |   1. A  can_rx      SYNC -> read frames -> security checks -> flood -> dispatch table    |
 (fork) <---+   2. B  v2v         neighbouring vehicle step, UDP receive, 20 km/h request            |
  pipes  ---+   3. B  thermal     fan, battery over-temperature -> vehicle_set_battery_fault()       |
            |   4. B  nav_replan / nav_move (5 s) / gps (5 s) / dtc_monitor / obd                    |
            |   5. A  obstacle    fusion + TTC                                                       |
            |   6. A  drive       arbitration -> PID -> PWM -> motor, state, media                   |
            |   7. A  battery     coulomb counting, regen, low-battery flag                          |
            |   8. A  dashboard   every 5 s                                                          |
            |   9.    telemetry   JSONL record (only with --telemetry)                               |
            +---------------------------------------------------------------------------------------+
                  | UDP 127.0.0.1:5005 / 5006                          | telemetry.jsonl
            neighbouring vehicle (fork)                        dashboard/app.py (Flask, SSE) -> browser
```

## Technology stack

- C11, GCC, POSIX (`fork`, `pipe`, `waitpid`, UDP sockets), GNU Make, Bash
- Python 3 with Flask for the dashboard backend
- HTML, CSS and JavaScript with Chart.js 4.4.1 (bundled in `dashboard/static/vendor/`)

## Prerequisites

Linux or WSL (Ubuntu), with:

```sh
sudo apt install build-essential python3 python3-venv
```

`python3-venv` is optional: without it the dashboard launcher bootstraps pip itself (this needs internet access once).

## Build

```sh
make clean && make        # builds build/smartev (Person A + Person B + telemetry)
make stub                 # Person A standalone build with the log-only Person B stub
```

## Running the simulation

```sh
bash run.sh                     # build and run the 70 s drive, log saved to logs/output.log
bash run.sh --battery 21        # low-battery scenario
bash run.sh --live             # live text dashboard in the terminal (250 ms per tick)
bash run.sh --scenario scenarios/far_obstacle.scn   # scripted drive read from a file
./build/smartev --help          # options: --battery PCT  --ticks N  --tick-ms MS  --telemetry FILE  --scenario FILE  --live
bash run_scenarios.sh           # all three scenarios -> output/<scenario>/
```

Each run writes `gps.csv` and `dtc_report.txt` to the current folder.
`run_scenarios.sh` gives every scenario its own folder with `simulation_output.txt`,
`gps.csv`, `dtc_report.txt` and `telemetry.jsonl`:

| Scenario | Command |
|---|---|
| Normal drive, 80 % charge | `build/smartev --battery 80` |
| Low battery, 21 % charge | `build/smartev --battery 21` |
| Starts below 20 % (limited from t = 0) | `build/smartev --battery 19` |

Sample outputs of these runs are in `docs/sample_output/`.

### Scenario file (`--scenario FILE`)

The scripted drive (driver requests, obstacle distances and closing speed, road
closure, attack/flood times, temperature profile, OBD-II times) can be read from
a text file of `key = value` lines. `scenarios/default.scn` lists every key with
the assignment's values (running it gives the same drive as the built-in one);
`far_obstacle.scn`, `slow_closing.scn` and `early_hot_battery.scn` change a few.
Unknown keys or out-of-range values stop the run with exit code 2 and a
`file:line` message. The UDP V2V neighbour keeps its own timing.

### Live text dashboard (`--live`)

`--live` redraws an ANSI text panel every tick: speed, PWM duty, battery bars,
state with the deciding source, media, warnings and the latest events. The normal
event lines are not printed in this mode; run without `--live` for the full log.

## Running the dashboard

```sh
sh dashboard/run_dashboard.sh   # or: make dashboard
```

Then open <http://127.0.0.1:5050/>. On first use the script creates a virtual
environment in `~/.venvs/smartev-dashboard` and installs Flask. Use
`PORT=8080 sh dashboard/run_dashboard.sh` for another port. Stop it with Ctrl+C.

Choose a scenario and a speed (ms per simulated second), then press **Start**.
After the run, **Verify telemetry against C output files** compares the telemetry
with the run's terminal log, `gps.csv` and `dtc_report.txt`.

## Testing

```sh
bash tests/run_tests.sh         # or: make test
```

This builds and runs:

- **Person A unit tests:** CAN frame, security, dispatch, scheduler, sensor script, vehicle, PID, arbitration, media, drive, battery, obstacle, missions.
- **Person A integration test:** the real controller with a Person B mock (`tests/mocks/`).
- **Person B unit tests:**
  - `test_navigation`: A* compared against breadth-first search from every free cell, plus the road closure.
  - `test_diagnostics`: GPS formula, DTC lists, OBD encoding and ISO-TP framing, thermal thresholds, V2V message filter.
- **Real integration test:** `test_personb_integration` runs the real controller with the real Person B and checks the timeline tick by tick.
- **`tests/e2e.sh`:** Person A's end-to-end log checks, run against the Person B stub they were written for.
- **`tests/e2e_integrated.sh`:** end-to-end checks of the full program:
  - the terminal log, `gps.csv`, `dtc_report.txt` and telemetry;
  - a killed sensor process;
  - a busy UDP port;
  - that two runs give the same output.

Dashboard API tests (with the dashboard running):

```sh
python3 dashboard/tests/test_dashboard_api.py
```

## Directory structure

```
.
├── Makefile                  build, stub, test, scenarios, dashboard, clean
├── run.sh                    compile + run one drive, log to logs/output.log
├── run_scenarios.sh          run the three scenarios into output/
├── include/                  Person A headers + shared contract (integration.h, can_ids.h, vehicle.h)
├── src/                      Person A: controller, sensor simulator, CAN, scheduler, control, battery, obstacle
│   └── personb/              Person B: navigation, gps, v2v, thermal, dtc, obd, personb (integration), telemetry
├── integration/stub/         log-only Person B stand-in (Person A standalone build and tests)
├── tests/                    unit, integration and end-to-end tests (mocks/ = Person B test double)
├── dashboard/                Flask backend, verify.py, templates/, static/ (JS, CSS, Chart.js), tests/
├── scenarios/                example scenario files for --scenario
├── docs/sample_output/       outputs of the three scenarios
└── logs/                     run.sh output (not tracked)
```

## Design notes

- **CAN identifiers.** IDs other than 0x160 (road closure) and 0x666 (attack frame) are project conventions; see `include/can_ids.h`. OBD responses use 0x7E8.
- **Fan thresholds.** The 90 °C / 80 °C fan thresholds are this project's choice; the scenario's 95 °C and 78 °C readings cross them at 45 s and 50 s.
- **Battery at 0 %.** The assignment defines nothing below the 20 % limit, so this project adds a critical-charge stop: when the pack reaches 0 % the car is braked to a stop and held (state source `battery-empty`, warning `BATTERY_EMPTY`), ranked with the battery fault. It is released only if the charge recovers to 5 %, which cannot happen while standing. In the 21 % run this happens at t = 46 s.
- **Music and regeneration.** Music is muted exactly while the state is BRAKE and restored once the car stands. Regeneration (+0.02 % per km/h lost) is credited only while braking (obstacle or fault stop), not for the V2V slowdown.
- **V2V speed limit.** The 20 km/h V2V limit applies to the target speed. The car slows with the friction brakes and drag of the motor model, so in the normal run it goes from 33.3 km/h at t = 35 to 20.6 km/h at t = 36 and 20.0 km/h at t = 37, rather than dropping instantly.
