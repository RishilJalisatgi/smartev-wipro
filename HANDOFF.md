# SmartEV Challenge – Person A – HANDOFF (Stage 4)

## 1. Completed functionality (Stages 1–4)

| Area | Status |
|---|---|
| Project skeleton, `run.sh` (compile + run + keep previous log) | Done |
| Controller (parent) + sensor simulator (child via `fork()`) | Done |
| Two pipes: `SYNC` (controller→sensor) and frames (sensor→controller), lock-step per tick | Done |
| CAN frame struct (ID, length, ≤8 data bytes, checksum), 12-byte wire format, pipe I/O with partial-read/EINTR/EOF handling | Done |
| Checksum = XOR of ID bytes, length, data bytes | Done |
| Security: reject unknown ID, wrong length, bad checksum, malformed length (>8) | Done |
| Flood detection: >5 valid frames of one ID in a tick → flood reported, all frames of that ID in that tick dropped | Done |
| Function-pointer handler table (`can_dispatch_t`), runtime registration (Person B registers its own) | Done |
| Cooperative scheduler table (`scheduler_t`), tasks `can_rx` (every tick) and `dashboard` (every 5 s) | Done |
| Bit-flag warnings (`warnings.h`) incl. transient CAN-security flags cleared every tick | Done |
| Fixed-width types in frames / vehicle data | Done |
| Dashboard every 5 s (speed, PWM, battery, state, media, warnings) | Done (shows real fields; values are placeholders until stage 2) |
| Sensor script for the whole 70 s scenario (all assignment frames) | Done |
| Person B integration API + log-only stub + test mock | Done |
| Command line: `--battery PCT`, `--ticks N`, `--tick-ms MS` | Done |

### Added in Stage 2

| Area | Status |
|---|---|
| State machine CRUISE / SLOW / BRAKE / STOPPED + safety-priority arbitration (`arbitration.c`, pure function) | Done |
| Priority: battery fault > obstacle > V2V > low battery > driver. Fault/obstacle force target 0 (hold); V2V (cap) and low-battery (30 km/h) limits combine with the driver request via `min()`, so a lower-priority request can never raise a limit | Done |
| PID (`pid.c`): derivative on measurement, clamped 0..100, anti-windup, bumpless preload | Done |
| PWM duty 0..100 % from the controller output (`pwm_from_output`) | Done |
| Plant model (`motor.c`): 120 km/h at 100 % duty, drag, friction brakes 10 km/h/s | Done |
| Driver requests: 40 km/h wake-up (t=0), 90 km/h highway (t=10), clamp 0..120 | Done |
| Speed warning `WARN_OVERSPEED` strictly above 80 km/h (+ `WARNING` log line on raise/clear) | Done |
| Media: starts on wake, muted while a fault/obstacle hold is active, restored after (`media.c`) | Done |
| V2V slowdown request from Person B honoured for N ticks, then released | Done |
| Closed loop over CAN: PID uses the speed frame received through the pipe | Done |
| Task order each tick: A `can_rx` → B tasks → A `drive` → A `dashboard` | Done |

### Added in Stage 3 (Mission 2 battery) and Stage 4 (Mission 3 obstacle)

| Area | Status |
|---|---|
| Coulomb counting (`battery.c`): 50 Ah, 100 A, each tick counted as 10 s → **0.5556 % per driving tick**; start 80 % or `--battery PCT`; clamped 0..100 | Done |
| "Driving" = car moving (actual speed > 0 at the end of the tick); standing still draws nothing | Done |
| Low-battery flag: charge strictly **< 20 %** sets `vehicle.low_battery_active` → arbitration limit 30 km/h (state SLOW, `WARN_LOW_BATTERY`, one `WARNING LOW BATTERY` log line). A start below 20 % is limited from tick 0 | Done |
| **21 % proof run**: `bash run.sh --battery 21` (saved as `logs/output_battery21.log`): 20.44 % after t=0, LOW BATTERY at t=1 (19.89 %), SLOW from t=2, speed never above 30.0 km/h | Done |
| Regenerative recovery: **+0.02 % per km/h of speed lost** per tick, capped at 100 %, `REGEN` log line when ≥ 1 km/h lost in a tick | Done |
| Sensor fusion (`obstacle.c`): inverse-variance mean of LiDAR (var 0.04) and camera (var 0.16): 18.0 / 19.0 m → **18.20 m**, var 0.032 | Done |
| TTC = fused distance / LiDAR closing speed = 18.2 / 10 = **1.82 s**; strictly **< 2.0 s** sets `vehicle.obstacle_active` → BRAKE at t=20 (same tick the frames arrive), music MUTED, STOPPED at t=27, held while frames continue | Done |
| Obstacle clear at 30 s (frame 0x122 wipes the readings) → brake released, music restored, car resumes the driver request | Done |
| Speed limiter in `drive.c` (new): a binding cap (low battery, V2V) is never exceeded; trims the ≤ 1 km/h PID overshoot that appeared at 31.0 km/h under the 30 km/h limit | Done |
| New tasks in the scheduler table; tick order now **A `can_rx` → B tasks → A `obstacle` → A `drive` → A `battery` → A `dashboard`** | Done |

**Not implemented in Person A's part:** nothing from the assignment's Person A scope is open. Open points are listed in section 7 (battery at 0 %) and section 8.

## 2. Project structure

```
smartev/
├── run.sh                     # bash run.sh [--battery PCT] [--ticks N] [--tick-ms MS]
├── HANDOFF.md
├── include/                   # shared + Person A headers
│   ├── can_frame.h  can_ids.h  can_dispatch.h  can_security.h
│   ├── scheduler.h  warnings.h vehicle.h  sensor_sim.h
│   ├── controller.h logging.h  integration.h   # integration.h = Person B contract
│   ├── pid.h  motor.h  arbitration.h  media.h  drive.h      # Stage 2
│   ├── battery.h  obstacle.h                                # Stage 3 / 4
├── src/                       # Person A
│   ├── main.c  controller.c  sensor_sim.c
│   ├── can_frame.c  can_dispatch.c  can_security.c  can_handlers.c
│   ├── scheduler.c  vehicle.c  warnings.c  logging.c
│   ├── pid.c  motor.c  arbitration.c  media.c  drive.c      # Stage 2
│   ├── battery.c  obstacle.c                                # Stage 3 / 4
├── integration/stub/personb_stub.c   # log-only stand-in for Person B (replace)
├── tests/
│   ├── run_tests.sh           # builds and runs everything below
│   ├── testlib.h
│   ├── test_can_frame.c  test_security.c  test_dispatch.c
│   ├── test_scheduler.c  test_sensor_script.c  test_vehicle.c
│   ├── test_pid.c  test_arbitration.c  test_media.c  test_drive.c   # Stage 2
│   ├── test_battery.c  test_obstacle.c  test_missions.c             # Stage 3 / 4
│   ├── test_controller_integration.c      # real fork/pipes + Person B mock
│   ├── mocks/personb_mock.c/.h            # Person B test double
│   └── e2e.sh                             # (was e2e_stage1.sh) runs `bash run.sh`, checks the logs
└── logs/output.log  output_battery21.log   # sample logs: default run, 21 % run
```

Stage 2 created: the files marked `# Stage 2`. Modified: `vehicle.h` (+`awake`, `obstacle_active`, `low_battery_active`), `controller.h/.c` (drive task, task order), `run.sh` (`-lm`), `tests/run_tests.sh`, `tests/e2e_stage1.sh`, `tests/test_controller_integration.c`, `tests/mocks/personb_mock.*` (per-tick trace).

Stages 3–4 created the files marked `# Stage 3 / 4`. Modified: `controller.h/.c` (obstacle + battery tasks and state), `arbitration.h/.c` (`limited` output flag), `drive.c` (speed limiter), `tests/run_tests.sh`, `tests/test_controller_integration.c`, `tests/e2e_stage1.sh` → renamed `tests/e2e.sh`. **Person B contract unchanged**: `vehicle.h` differs only in two comments (no type or signature changed); `integration.h`, `can_ids.h`, `can_dispatch.h`, `scheduler.h`, `vehicle.c` and the stub are byte-identical to Stage 2.

## 3. Build and run

All inside WSL/Ubuntu (also works on any Linux with gcc):

```bash
bash run.sh                    # compile (-Wall -Wextra -std=c11), run 70 s drive, log to logs/output.log
bash run.sh --battery 21       # Mission 2 low-battery proof run (30 km/h limit)
bash run.sh --ticks 20         # stop early
bash run.sh --tick-ms 1000     # real-time pacing (default: as fast as possible)
bash tests/run_tests.sh        # all tests
```

No `chmod` needed. The previous log is kept as `logs/output.prev.log`.
Exit code: 0 on success, 1 on runtime failure (e.g. sensor process died), 2 on bad arguments.

## 4. Tests performed (all inside Linux, gcc 0 warnings)

`bash tests/run_tests.sh` → **ALL TESTS PASSED** (3 consecutive runs, Stage 4).

| Test | Checks | Covers |
|---|---|---|
| test_can_frame | 22 | checksum (hand-computed 0xE8), build limits, encode/decode, u16 helpers, pipe write/read, clean EOF vs truncated frame |
| test_security | 38 | unknown ID, short/long length, every single-bit checksum flip, data corruption, len>8, rejected frames don't count to flood, exactly 5 OK / 6 = flood, 8-frame flood, per-tick reset, stats |
| test_dispatch | 15 | function-pointer dispatch + ctx, duplicate/oversize/NULL/full-table registration, unknown ID not dispatched |
| test_scheduler | 13 | period, offset, registration order, table limit, bad args |
| test_sensor_script | 269 | every scripted frame at its assignment time (0,10,15,16,17,20–29,25,30,45–65, OBD 60/61/65), valid checksums, no accidental floods, buffer truncation safe |
| test_vehicle | 17 | transient vs persistent warnings, flag bits distinct, string formatting, request/reading storage, Person B API |
| (stage 1 part) | | real fork+pipes with Person B mock: counts of rejects/flood (1/1/1/1, 8 dropped), road-closed forwarded once at 25 s as (4,7), 71 temperature frames each, 6 OBD frames, B tasks run after A's rx task, B calls into `vehicle_*` API, B-not-registered ⇒ its IDs rejected, battery override, no zombie / fd leak |
| test_pid | 22 | P / I / D terms, clamps, anti-windup, derivative-on-measurement, preload, PWM mapping, plant top speed 120, equilibrium duty (75 % @ 90, 33 % @ 40), brake floor, no negative speed |
| test_arbitration | 146 | each priority rule, clamping, limit combination, and an **exhaustive 16-combination x moving/standing sweep** proving higher priority always wins and no target exceeds the request |
| test_media | 8 | OFF/wake/mute/restore transitions |
| test_drive | 101 | closed loop: asleep until request, wake→CRUISE+music, settles at 40 (±1) then 90 (±0.5, peak <91), warning only >80, V2V 5-tick cap and recovery, obstacle flag → BRAKE→STOPPED, music muted, driver cannot override, resume + unmute on clear, battery fault stop/hold/resume, low-battery 30 km/h limit, obstacle beats V2V+low battery |
| test_battery | 34 | 0.5556 %/tick from 50 Ah / 100 A / 10 s, regen 0.02 %/km/h, 100 % cap, 0 % floor, strict `< 20 %` (20.0 not low, 19.999 low), start at 21 / 20 / 19 %, flag follows charge back up via regen, standing still draws nothing, arbitration → 30 km/h |
| test_obstacle | 66 | fusion 18.0/19.0 → 18.2 m var 0.032, closer to the better sensor, symmetry; TTC 1.82 s; threshold strictly < 2.0 s (exactly 2.0 → no brake); surprise-style changes (farther, slower closing 8 m/s, 9.9 m/s, 10 m); fused value not LiDAR alone decides; not closing → no brake; single sensor; fail-safe hold with no new frames; clear releases |
| test_missions | 99 | closed loop obstacle → drive → battery (no processes): **21 % run** (limit from t=1, max speed ≤ 30.0, settles 30, never drains less), 80 % run unlimited, 15 % limited from t=0; **Mission 3** brake in the same tick as the frames, music muted, driver cannot override, stopped before 30 s, resume + unmute at clear; regen total = 0.02 × km/h lost; recompute of final charge; 100 % cap; far obstacle ignored; **obstacle + low battery + V2V + driver at once**, battery fault outranks obstacle clear |
| test_controller_integration | 91 | (above, updated for the new timeline) plus full timeline from the real process pair: wake at 0 s, ~40 km/h, 90 km/h + overspeed, loop survives the 16 s flood, V2V holds 20.0 km/h for 5 s then recovers, battery fault 55–65 s: BRAKE→STOPPED with music muted, resume with music |
| e2e.sh | 57 | `bash run.sh` exit 0, no warnings, both processes started, 40/90 requests, dashboard ×15, **15 s unknown ID + wrong length, 16 s flood of 8, 17 s bad checksum**, no security events elsewhere, LiDAR 18.00/camera 19.00 arrive, previous log kept, args (`--battery 21`, `=55.5`, invalid → exit 2), no leftover processes, deterministic output, killed sensor child → error + exit 1 without hang |

Stage 3/4 additions to the e2e: FUSION line (18.20 m, TTC 1.82 s), CRUISE→BRAKE→STOPPED→CRUISE with music MUTED/PLAYING, REGEN only at t=20..27, 79.44 % after t=0 and 44.5 % at the end, strictly falling dashboards; `--battery 21` (LOW BATTERY at t=1, one warning only, **no speed above 30.0 km/h anywhere in the log**), `--battery 19` (limited from t=0), `--battery 20`. The awk-based checks were negative-tested against deliberately corrupted logs.

Mutation check (new tests must fail when the feature is broken): TTC limit 1.5, plain-average fusion, `<= 20` threshold, 1 s instead of 10 s per tick, no 100 % cap, limiter removed, regen disabled → every mutant detected.

Also run: ASan + UBSan build of the full program (default, `--battery 21`, `0`, `100`) → no findings; `-Wall -Wextra -Wpedantic -Wshadow -Wconversion` on the new modules → no warnings.

Observed behaviour (default run, stub B): 40 km/h reached at t≈6 (0.7 km/h overshoot, PWM settles ≈33 %); 90 km/h request at t=10 → overspeed warning at t=16 (80.8 km/h); **obstacle at t=20** (85.5 km/h): BRAKE, stopped at t=27, held to t=30, resumes; overspeed again at t=41 (81.2 km/h); 90.0 km/h at t≈55 with PWM 75 %; charge 79.44 % (t=0) → 66.7 % (t=30) → 44.5 % (t=70).

Sample from `logs/output.log`:
```
[t=015] SECURITY  REJECT unknown CAN id 0x666 (len 2)
[t=015] SECURITY  REJECT wrong length id 0x100: got 5, expected 2
[t=016] SECURITY  FLOOD id 0x100: 8 frames in one tick (limit 5), frames dropped
[t=017] SECURITY  REJECT bad checksum id 0x100: got 0x59, expected 0x03
```

## 5. Design decisions / assumptions (please review)

1. **Tick range**: ticks 0..70 inclusive (`CTRL_DEFAULT_DURATION_TICKS`). 1 tick = 1 s of vehicle time; no sleeping unless `--tick-ms`.
2. **CAN IDs other than 0x160 / 0x666 are my own** (assignment doesn't give them) – see `include/can_ids.h`. Payloads are big-endian.
3. **Lock-step**: controller sends `SYNC(tick, actual speed)` on a second pipe; sensor replies with the tick's frames then `TICK_END(tick)` (0x7FF). `SYNC`/`TICK_END` are transport, not in the handler table; a forged TICK_END with the wrong tick number is rejected as an unknown ID. The sensor reports the controller's *actual* speed in the speed frame (needed in Stage 2 for PID feedback).
4. **Check order** in security: length>8 → checksum → unknown ID → expected length → flood count. The 15 s attack frames therefore report as UNKNOWN_ID / BAD_LENGTH (valid checksum) and the 17 s frame as BAD_CHECKSUM.
5. **Flood policy**: only frames that pass the other checks count. When a tick has >5 frames of one ID, *all* of that ID's frames in the tick are dropped (the 16 s legit speed frame is among the 8).
6. **Sensor script also generates Person B's scenario frames** (temperatures every tick: coolant 70→95 °C @45–49 →78 @50+, battery 35→65 °C @55–64 →40 @65+; OBD requests @60: speed 0x0D, coolant 0x05, charge 0x5B, DTC read; OBD clear attempts @61 (should be refused, 65 °C) and @65 (allowed, 40 °C)). Scenario shape is in `sensor_script_frames()` in `src/sensor_sim.c`; Person B may request changes. OBD request payload = `[mode, pid]`.
7. Obstacle frames are sent each tick 20..29 with constant values (LiDAR 18.00 m, camera 19.00 m, closing 10 m/s); `OBSTACLE_CLEAR` at 30.

8. **Plant & tuning** (`motor.h`, `drive.h`): my own simple model (assignment gives none): accel 0.12 km/h/s per % duty, drag 0.1/s, brakes 10 km/h/s; PID Kp 4, Ki 1, Kd 0.5 at dt = 1 s (plant integrated in 10 sub-steps). 90 km/h therefore takes ≈20 s from 40 km/h.
9. **State naming**: BRAKE = safety braking (fault/obstacle) while moving; STOPPED = standing (asleep, held by fault/obstacle, or driver asked for 0); SLOW = any binding restriction (V2V, low battery, driver below current speed). Music is muted for the *whole* fault/obstacle hold (braking and the stopped period), restored when the hold ends; V2V/low-battery slowdowns do not mute.
10. **Person B request timing**: B's tasks run before A's `drive` in the same tick, so `vehicle_request_v2v_slowdown(v, 20, 5)` called in tick N is active for ticks N..N+4; `vehicle_set_battery_fault()` acts in the same tick.
11. Driver request clamp is 120 km/h (`SPEED_MAX_KMH`); the plant only approaches 120 asymptotically.

12. **Driving = moving** (speed > 0 at the end of the tick draws 100 A, including the braking ticks and the tick in which the car starts). Standing still (asleep, held by obstacle/fault) draws nothing. The assignment only says "100 A while driving".
13. **Regeneration applies to any speed loss** (+0.02 % per km/h lost in a tick, measured on the 0.1 km/h plant speed), not only to the obstacle brake: V2V slowdowns and the battery-fault stop also regenerate. Applied together with that tick's drive draw, capped at 100 %.
14. **Low-battery threshold is literal** (`< 20 %`, no hysteresis). Regeneration can lift the charge back above 20 % and the limit then lifts too (logged as "low battery cleared"); never happens in the scenario.
15. **Obstacle rules**: fused distance uses both sensors when both have data, else the single one; closing speed exists only from the LiDAR (camera-only data can never trigger a brake). TTC strictly `< 2.0 s` brakes; `>= 2.0 s` with fresh data releases. Readings persist until the 0x122 "cleared" frame, so if frames simply stop the last decision is held (fail-safe). Constants in `obstacle.h`.
16. **Music is muted for the whole obstacle hold** (braking *and* standing, until the clear at 30 s) – same policy as for the battery fault (see 9). The assignment says "while braking"; if the examiner wants it un-muted once STOPPED, change `media_update` to take `state == BRAKE` instead of `safety_hold`.
17. **Speed limiter** (drive.c): when a V2V cap or the low-battery limit is binding and the speed is within the brake band above it, speed is trimmed to the cap. Far above the cap, friction brakes (floored at the cap) still do the slowing, so there is no instant jump.
18. **Task order** matters: `obstacle` runs before `drive` (the brake starts in the tick the frames arrive); `battery` runs after `drive` (it needs this tick's speed; the flag it sets limits the speed from the *next* tick, so at 21 % the limit applies from t=2). Person B's OBD charge answer (0x5B) reads the value from the previous tick's battery step.

## 6. Shared interfaces for Person B

Include: `integration.h`, `can_ids.h`, `can_dispatch.h`, `scheduler.h`, `vehicle.h`, `can_frame.h`.

**B must provide** (replace `integration/stub/personb_stub.c`):
```c
int  personb_init(const smartev_services_t *svc);  // 0 = ok
void personb_shutdown(void);
// svc->vehicle, svc->dispatch, svc->scheduler
```
Inside `personb_init`:
- Register handlers for B's IDs with
  `can_dispatch_register(svc->dispatch, id, expected_len, handler, ctx, "name")`
  where `typedef void (*can_handler_fn)(const can_frame_t *f, void *ctx)`.
  **Until registered, 0x140 coolant, 0x150 battery temp, 0x160 road closed, 0x7DF OBD are "unknown" and rejected as attacks.** Handlers only see frames that already passed checksum/length/flood checks.
  Payloads: `0x140`/`0x150`: `i16` in 0.1 °C; `0x160`: `u8 row, u8 col`; `0x7DF`: `u8 mode, u8 pid` (len 2).
- Register periodic tasks with `sched_add(svc->scheduler, name, period, offset, fn, ctx)` (`void fn(void *ctx, uint32_t tick)`). A's `can_rx` runs first each tick, so B's tasks see current-tick data.
- Act on the car **only** through these (priority arbitration is Stage 2; signatures are stable):
  ```c
  void vehicle_request_v2v_slowdown(vehicle_t *v, uint16_t cap_kmh, uint32_t duration_ticks); // V2V: 20 km/h, 5 s
  void vehicle_set_battery_fault(vehicle_t *v, bool active);   // thermal: true = stop + hold, false = allow resume
  void vehicle_get_info(const vehicle_t *v, vehicle_info_t *out); // speed (0.1 km/h), battery %, state, warnings, tick
  ```
- B's own warning bits may be added to `warnings.h` (bits 5–7 and 12+ are free).
- Build with B's code: `PERSON_B_SRC="path/b1.c path/b2.c" bash run.sh` (default is the stub). B's code must not define `main`, must not use the ID/IDs already registered by A (registration of a duplicate fails), and must write output via `ev_log(tick, tag, fmt, ...)` from `logging.h` if it wants log lines in the same format.
- Things B owns and A did not implement: A*, `gps.csv`, UDP V2V receiver, thermal/fan, DTC linked list, OBD responses, B's dashboard parts.

## 7. Known issues / limitations

- State is derived from the speed at the start of the step, so the tick in which the car reaches 0 km/h still reports BRAKE (STOPPED follows next tick).
- After leaving hard braking the speed can overshoot the target by ≈0.6 km/h (seen at 55 s).
- Security warning flags set at 16 s and 17 s are not visible on the 5-second dashboard (only the 15 s one is); the events appear as `SECURITY` log lines.
- `CTRL_RX_BUFFER_FRAMES` = 64 frames per tick; excess valid frames are dropped and counted (`overflow_dropped`), never seen in the scenario.
- A forged TICK_END with the *correct* tick number injected early would truncate that tick's frames; the sensor pipe is treated as a trusted transport for framing.
- `--ticks` accepts 1..65535 (tick is sent as u16).

- **Battery at 0 %**: in the `--battery 21` run the pack is empty at t≈48 and the car keeps driving at 30 km/h (charge is clamped at 0, nothing stops the car). The assignment defines no behaviour below 20 % except the limit; a "stop at 0 %" rule would be a possible bonus safety feature (and would need an arbitration source).
- At 21 % the first limited tick is t=2 (charge falls below 20 % at the end of t=1); speed is below 30 km/h by then (23.8), so the limit is never actually exceeded.
- The `REGEN` log lines appear for every tick that loses ≥ 1 km/h (7 lines for the obstacle stop at t=20..26).
- The e2e check "no speed above 30.0" greps `speed=` / `speed ` numbers in the log; the `--battery 21` proof is `logs/output_battery21.log`.

## 8. Remaining tasks

**Person A (Stage 5, packaging only):**
- Final documentation / report: the assignment's report is a **requirement → function → test result table** (5 points). All data for it is in sections 1 and 4 above.
- Final ZIP (source, `run.sh`, `logs/output.log`, `logs/output_battery21.log`, `gps.csv` once Person B delivers it, report).
- Surprise-round preparation: every member should be able to predict results for a changed input. Good candidates: LiDAR/camera distance or closing speed (TTC threshold, `tests/test_obstacle.c`), start charge (`--battery`), 90 km/h request, flood size. Per-tick drain is 0.5556 %; fused distance = (d1/0.04 + d2/0.16) / 31.25.

**Person B (unchanged, still to be integrated):** A*, `gps.csv`, UDP V2V receiver, thermal/fan, DTC list, OBD responses, B's dashboard parts. Replace `integration/stub/personb_stub.c`; the integration API signatures did not change in Stages 3–4.

## 9. Exact next step

Ask the user whether to (a) write the requirement/function/test report table and the final ZIP (Stage 5), (b) decide the two open policy questions – unmute the music once the car is STOPPED (design decision 16) and "stop at 0 % charge" (section 7) – or (c) wait for Person B's code and run the combined regression with `PERSON_B_SRC="..." bash run.sh` and `bash tests/run_tests.sh` (the integration test already runs against a Person B mock).
