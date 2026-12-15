# Radar traction control: record of tests and changes

Thesis: *Radar-Based Traction Control for AMRs* (Sabby Robby, ROS 2 Jazzy).
This file records **every test, finding and change on the radar / slip / traction-controller side from 13 Dec 2026 on**, so each step can be shown and traced.

Each entry says: what was done, why, the evidence (measured numbers), the exact change (files, diff), where the original is saved, how it was tested, and its status.
Times are local (CET). Robot computer: Intel NUC (`mero_2`); analysis laptop: `~/vesc_ws`.

---

## Index

| # | Date | Entry | Status |
|---|---|---|---|
| R1 | 2026-12-13 | Watch-only drive (IT2-FLC dry run) on a normal floor | done |
| R2 | 2026-12-13 | Offline replay: false-alarm fixes A, C, A+C, AH | done |
| R3 | 2026-12-13 | Offline replay: T1-FLC vs IT2-FLC on the same data | done |
| R4 | 2026-12-13 | Change: low-speed / speed-up slip gate + slip deadband 0.05 (IT2 and T1) | **approved 14:39, in `src` on the laptop; not yet committed / built on the NUC** |

Navigation entries (same file, so every change is in one place):

| # | Date | Entry | Status |
|---|---|---|---|
| N1 | 2026-12-13 | Planner: straight line for corridor goals up to 25 m (`analytic_expansion_max_length` 12 → 25) | on the robot, commit `6ec7b0a` |
| N2 | 2026-12-13 | Left-wall U-turn got stuck (13:33): cause analysis | analysed, fix in testing |
| N3 | 2026-12-13 | Simulator test matrix (34 scenarios) for "never get stuck" | done: W2 best (31/34; base 27/34) |
| N4 | 2026-12-13 | W2 applied: forward escape + obstacle zones + 200 ms timeout | on the robot: commits `6228873` (FLC) + `320cb52` (nav), live values verified ~16:00 |
| N5 | 2026-12-13 | First robot drives with W2 (16:06–16:13): back-up at start, zig-zag, stuck at the left wall | analysed; S2 spin recovery NOT reliable (sim); near-wall goals = main cause |

---

## R1 — Watch-only drive (IT2-FLC dry run), 2026-12-13 14:19–14:21

**Why:** before letting the traction controller act on the motors (plan step D3), check what it *would* do on a normal floor, where the correct answer is "almost nothing".

**Setup**
- Bringup: `ros2 launch ros2_vesc_drv vesc_driver_node_phase2.launch.py gui:=false arm:=it2 flc_dry_run:=true` (started ~14:07)
- Verified watch-only before driving:
  - live parameter `/it2_flc dry_run = True`
  - code `it2_flc_node.py:283–284`: in dry run `_on_timer` publishes `/flc/delta_d` and returns **before** any motor command
- Live settings (`ros2 param dump /it2_flc`): `dd_max 0.05`, `max_wheel_speed 6.9`, `slip_deadband 0.02`, `fou_s 0.25`, `fou_w 0.10`, reduction `absolute`
- Slip estimator: `k 0.983`, `median_window 5`, `ema_alpha 0.4`, `vego_min 0.05`, `gate_frames 5`
- Nav2: 0.4 m/s cruise, turn on the spot (Lattice planner + RPP), commit `6ec7b0a`
- Drives: 4 Nav2 goals of ~8 m along the corridor; goals 2 and 4 start with a U-turn
  - 14:19:12–14:19:33
  - 14:19:44–14:20:22
  - 14:20:33–14:21:04
  - 14:21:09–14:21:40
- Logger (listen only): `flc_live.py` → `/var/tmp/flc_dry_1213.csv` on the NUC. Columns: time, wheel speed (odom), turn rate, radar speed, slip, Δd, max Δd per 0.1 s. Copy: `direction_test/flc_gate_draft/data/`

**Results** (tool `dry_ana.py`; Δd = duty the controller would subtract)

| Wheel speed | Time | Radar / wheel speed | Slip (median) | Controller would cut |
|---|---|---|---|---|
| 0.37–0.45 m/s (cruise) | 56 s | **0.99** | +0.01 | > 0.005 duty only 7 % of the time, but spikes up to **0.025 = 33 %** of the duty (0.074) |
| 0.22–0.30 m/s | 5 s | 0.71 | +0.27 | — |
| 0.17–0.22 m/s (U-turn curves) | 24 s | **0.75** | **+0.23** | up to **0.019 = 47 %** of the duty (0.041) |
| turning on the spot | ~20 s | — | 0 (estimator holds 0) | 0 |

**Findings**
1. At cruise speed (0.4 m/s) radar and wheels agree (0.99): slip ≈ 0, as it should be on a normal floor.
2. **Fake slip below ~0.3 m/s:** the radar reads only 71–75 % of the wheel speed. This is the same low-speed effect measured on 12-07 / 12-12 (radar/wheels 0.74 @ 0.2, 0.86 @ 0.3, 0.95 @ 0.35, 1.00 @ 0.4 m/s). The robot does not slip at 25 % on a normal floor, so this is a measurement effect.
3. **Fake slip when speeding up:** the radar lags the wheels by ~0.4 s. Example 14:20:00.9: wheels 0.315 m/s, radar 0.163 m/s → slip 0.39.
4. ⇒ **Not ready to act on the motors (D3 blocked):** it would weaken the motors in every U-turn curve and every speed-up on a normal floor.

---

## R2 — Offline replay of R1 through the controller math: which fix removes the false alarms?

**Method:** `direction_test/flc_gate_draft/flc_replay_variants.py`
- Replays the logged slip and wheel speeds through the **unchanged IT2 controller math**: `it2_membership` from `it2_flc_node.py`, the same 4×3 rule base, Nie-Tan type reduction, and the live parameters.
- **Validation:** the replay reproduces the logged `/flc/delta_d` (median difference 0.00000, 99 % ≤ 0.0017; max 0.0241 vs logged 0.0246).

**Variants**
- **A:** slip counts as 0 while the wheel speed is < 0.33 m/s
- **C:** slip must stay ≥ 0.05 for ≥ 0.3 s
- **A+C:** both
- **AH:** slip counts only after the wheels have stayed ≥ 0.33 m/s for ≥ 1 s
- Delay-matched slip (wheel speed delayed 0.3–0.5 s): its check was weak (correlation 0.39 with the logged slip), so it is **not used**.

| Variant (95 s of driving) | Time cutting | Cuts > 0.005 duty | Biggest cut (% of duty) |
|---|---|---|---|
| none (as on the robot) | 36 s | 7.9 s | 40 % |
| A | 22 s | 3.5 s | 32 % |
| C | 18 s | — | 40 % |
| A+C | 5 s | — | 32 % |
| **AH** | 16 s (all tiny) | **0 s** | **9 %** |
| **AH + slip_deadband 0.05** | **2.2 s** | **0 s** | **9 %** |

**Why A+C was not enough:** all leftover false alarms are speed-ups out of a U-turn curve, where the wheels pass 0.33 m/s while the radar still reads ~0.16 m/s. Examples: 14:19:13, 14:20:01, 14:20:05–07, 14:20:46, 14:21:24–25.

**Trade-off of AH:** no traction control below 0.33 m/s or in the first second of a speed-up. The planned traction tests run at 0.4 m/s cruise, so they are covered. Wheel-spin at the very start of a drive would not be controlled.

---

## R3 — T1-FLC vs IT2-FLC on the same data (offline)

**Why:** T1 is the comparison controller (same rules, Type-1 sets). Note: [PLAN_NOV.md](PLAN_NOV.md) line 52 says "baseline vs IT2 (T1 skipped 24 Nov)". Running T1 on the robot again is a decision for the student and the supervisor.

**Method:** same replay, with the T1 math from `t1_flc_node.py` (`tri()` memberships, min t-norm, weighted average), the same launch values (`dd_max 0.05`, `max_wheel_speed 6.9`), and the same slip and wheel data.

| Normal floor, 95 s | IT2 | T1 |
|---|---|---|
| No fix: time cutting | 36 s (mostly tiny cuts) | 12 s |
| No fix: cuts > 0.005 duty | 7.9 s | 7.0 s |
| No fix: biggest cut | 40 % | 43 % |
| No fix: jumpiness (std of the change per 0.1 s) | 1.26 m-duty | 1.49 m-duty |
| With AH + deadband 0.05: biggest cut | 9 % | 9 % |

**Findings**
- Both controllers have the same false-alarm problem, and the same fix works for both.
- On a normal floor IT2 is a little smoother but reacts more often to small slip.
- The IT2-vs-T1 difference the thesis is about can only show under **real** slip.
- No separate T1 dry-run drive is needed: with the same inputs the output is fixed by the math, which the replay reproduces exactly.

---

## R4 — Change: low-speed / speed-up slip gate + slip deadband 0.05 (IT2 and T1) — APPROVED, in src

**Why:** removes the false alarms of R1 (evidence R2, R3) before the controller acts on the motors (D3).

**Original saved (for going back):** `direction_test/backup_2026-12-13_flc/`
- Contents: `it2_flc_node.py`, `t1_flc_node.py`, `slip_estimator.py`, `vesc_driver_node.launch.py`, `vesc_driver_node_phase2.launch.py`
- Taken from git commit `6ec7b0a`, with checksums in `MD5SUMS` and restore steps in `README.txt`
- md5: it2 `7c0003ac…`, t1 `eb1353c5…`

**Change** (drafts in `direction_test/flc_gate_draft/`, built by `make_gate_draft.py`; diffs `it2_flc_node.diff`, `t1_flc_node.diff`). The same change goes into both controllers:
1. New parameter `gate_wheel_omega = 2.3` rad/s, which equals 0.33 m/s. The wheel radius was measured from the R1 data: odom speed / FLC wheel ω = 0.1436 m.
2. New parameter `gate_hold_time = 1.0` s.
3. `slip_deadband`: 0.02 → **0.05**.
4. In `_delta_d()`, after the stale-input check: if the wheel ω is below `gate_wheel_omega`, return 0 and reset the timer. Otherwise return 0 until the wheels have stayed above it for `gate_hold_time`. Everything after that (fuzzy inference, rule base, type reduction) is **unchanged**.
5. Docstring note with the reason and the numbers.
6. **Off switch:** `gate_wheel_omega 0`, `gate_hold_time 0`, `slip_deadband 0.02` gives exactly the previous behaviour (tested below).

**Tests done (offline, nothing on the robot)** — `test_gate_replay.py`:
- Runs the **real controller classes** (original vs draft) at 50 Hz on the R1 data, in an isolated ROS domain, with `dry_run = True` and the nodes never spun.

| Controller | Time cutting | Cuts > 0.005 duty | Biggest cut |
|---|---|---|---|
| IT2 original | 36.4 s | 8.0 s | 40 % |
| **IT2 draft** | **2.1 s** | **0 s** | **11 %** |
| T1 original | 12.3 s | 6.9 s | 43 % |
| **T1 draft** | **1.4 s** | **0 s** | **11 %** |

- Off-switch check (draft with the gate off vs the original, goal 2 at 50 Hz): **max difference 0.000000**.
- Both drafts compile.

**Not yet shown:** that the controller still reacts to **real** slip. This needs a run on a slippery surface, which is parked for now.

**Status:**
- 2026-12-13 ~14:37: approved by the student ("ok do it").
- 14:39: the drafts were copied into `src/sabby_robby_hardware/ros2_vesc_drv/ros2_vesc_drv/` on the laptop. Checked: `src` is byte-identical to the reviewed drafts and both files compile.
- New md5: it2 `bf9dff54…`, t1 `3ebb16a2…` (originals: it2 `7c0003ac…`, t1 `eb1353c5…`).
- **Not yet** committed, pulled on the NUC, or built. The robot still runs the original code.

**Next steps after approval:**
1. Copy the drafts to `src`.
2. Build `ros2_vesc_drv` on the NUC (plain `colcon build`).
3. Repeat the watch-only drive (R1 procedure) and confirm the false alarms are gone on the robot.
4. Only then D3: the controller acting on the motors on a normal floor.

---

## N1 — Planner: straight line for long corridor goals (commit `6ec7b0a`)

**Why:** a 19.7 m goal at 13:52 drove a zig-zag: heading swung up to ±21°, and the path was 0.58 m off the straight line at 5 m.

**Cause:**
- The Lattice planner (in use since 12-12 for turning on the spot) can only drive in 16 fixed directions: 0°, 26.6°, 45°, … The corridor runs at 6.8° on the map.
- It only draws one smooth line to the goal within `analytic_expansion_max_length` (12 m). Longer goals zig-zag until 12 m before the goal.

**Change:** `sabby_nav/config/nav2_params.yaml:171` `analytic_expansion_max_length: 12.0 → 25.0`.

**Tests (simulator):**
- Same 19.7 m goal: 59 s → 50 s; heading swing 21° → 2°.
- With a box in the middle: 54 s, passed at 16 cm, 0 stops.
- All U-turns unchanged (U1 23 s, U2 26 s, X1 31 s, U4 28 s, straight 14 s).
- Approved by the student; on the robot since 14:17 (live value 25.0 verified).

## N2 — U-turn next to the left wall got stuck (robot, 13:33)

Start position: 0.5 m from the left wall. Sequence from the logged commands:
1. Forward + right curve 0.2 m — correct.
2. The controller started the turn on the spot ~13 cm too early. It aims 0.6 m ahead on the path, and that point was already past the planned turning place. The spin would hit the wall, so it stopped.
3. The recovery back-up (0.09 m/s, 0.29 m) drifted clockwise. Measured −2.2° over 0.22 m = **−10°/m** (wheel odometry). This swings the tail toward the left wall.
4. The tail corner touched the wall's no-go zone. From then on **every** move was refused (curve, spin, back-up; a "drive straight" escape too, because Nav2 1.3.14 checks the current pose first).

Joystick check 14:02–14:04: at full stick the robot is straight (forward +1.4°/m, backward +2.6°/m). Only the slow reverse turns.

Simulator fixes tried so far, from the real start pose:
- Planner keeps 5 cm more room: worse (stuck).
- Back-up looks 0.27 m behind: worse (stuck).
- Speed-scaled lookahead: slightly better (43 s vs 49 s).

The simulator did not reproduce the real stuck at first: it reversed perfectly straight. **N3 adds the measured reverse drift to the simulator.**

## N3 — Simulator test matrix "never get stuck" (started 14:45)

**Simulator:**
- `direction_test/nav_matrix/fake_base_real.py`: the real wheel dead zone, the curve under-turning measured 11-29, and new from 12-13: slow reverse turns −0.017 rad/s (= −10°/m at 0.09 m/s); forward drift +0.006 rad/s.
- Realistic forward-only camera with flicker; Nav2 with the robot's parameter file.

**34 scenarios** (`scen.py`):
- **U-turns from 15 positions:** middle; 0.5 / 0.9 / 1.1 m from the right and left walls; pointing toward a wall; glass doors; 1.3 m before the glass doors; lab end; short 2 m; goal on the other side.
- **Curves and turns:** lane change, diagonal, 90° turn on the spot, goal beside the robot, crooked start, 19.5 m long drive both ways.
- **Obstacles:** box in the middle; slalom; 1.1 m gap; person steps in; person standing 0.8 m ahead; box near the wall; two staggered boxes; box after a U-turn; chair at the side; two people; box on the goal; corridor fully blocked.

**Results — robot settings now (`base`, 6ec7b0a), 34 scenarios, 14:45–15:00:**
- **27 OK, 7 not OK.**
- 2 of the 7 are impossible on purpose: box on the goal (O11) and corridor fully blocked (O12). The robot waited safely in both, no contact.
- Real problems:
  - **Wall traps** — U06 (copy of the real 13:33 stuck), U07 (0.6 m from the left wall, nose 15° toward it), U13 (only 10 cm from the right wall).
  - **Two staggered boxes** — O07: the only way through is a 0.95 m gap beside the wall; the robot is 0.60 m wide.
  - **Two people in a line** — O10.
- Slow but OK:
  - Diagonal C02: 98 s, 3 back-ups.
  - Person 0.8 m ahead O05: 69 s, 11 s standing.
  - Goal beside the robot C04: 51 s.

**Wall-trap mechanism (sim, U06 = real 13:33 start, 15:12):**
1. The robot correctly turns right, away from the left wall, while creeping 0.3 m forward.
2. It stops at −25°. Its centre is then 0.58 m from the wall, exactly the spin radius, so turning further would scrape the left rear corner.
3. Backing up at −25° moves the tail 0.42 m toward the wall for every 1 m driven, so the back-up is refused too.
4. The only free move is **forward** (the nose already points away from the wall). That matches the student's observation ("it can go forward and take a turn right"), and it is variant V7.

**Variant V1 (obstacle set K5), same 34 scenarios:**
- Better:
  - diagonal 98 → 31 s
  - goal beside 51 → 29 s
  - U-turn 0.5 m from the right wall 44 → 24 s
  - person 0.8 m ahead 69 → 49 s (standing 11 → 2 s)
  - two people in a line: stuck → 38 s
- Worse: U12 (10 cm from the left wall) 44 s → stuck (twice).
- One long-drive failure was a simulator start-up glitch ("costmap timed out", PC overloaded); the re-run took 50 s, same as base.

**Variants compared** (results below as they come in):
- `base` = robot now (`6ec7b0a`)
- V1 = obstacle-passing set K5
- V2 = speed-scaled lookahead M3
- V3 = K5 + M3
- V5 = different controller (MPPI): STOPPED. Too heavy for the PC (481 control-loop misses in 3 runs), and it barely moved (its small speeds fall into the wheel dead zone).
- V6 = V1 + recovery back-up 0.4 m instead of 0.8 m (less tail swing)
- V7 = V1 + forward escape (back-up blocked → drive straight ahead 0.4 m, up to 3×)
- V1rev0 = V1 with a perfectly straight slow reverse (= what a reverse trim fix would give)

**Results 15:18** (sim; `ok` = reached the goal, time in s, b = back-ups; `--` = not reached in 200 s):

| scenario | base (robot now) | V1 obstacle set | V3 V1 + speed lookahead | V6 V1 + back-up 0.4 m |
|---|---|---|---|---|
| U02 U-turn 0.5 m from right wall | ok 44 b1 | ok 24 | ok 23 | ok 24 |
| U06 real 13:33 left-wall stuck | -- | -- | -- | (sim start failed, re-run) |
| U07 0.6 m from left wall, nose 15° to it | -- | -- | -- | -- |
| U12 10 cm from left wall | ok 44 b2 | -- | -- | -- |
| U13 10 cm from right wall | -- | -- | ok 46 b2 | ok 84 b6 |
| C02 diagonal | ok 98 b3 | ok 31 | ok 51 b1 | ok 30 |
| C04 goal beside the robot | ok 51 b1 | ok 29 | ok 33 | – |
| O04 person steps in | ok 47 b1 | ok 57 b1 | ok 55 b1 | ok 44 b1 |
| O05 person 0.8 m ahead | ok 69 b2 | ok 49 b1 | ok 60 b1 | ok 43 b1 |
| O07 two staggered boxes | -- | -- | -- | **ok 80 b2** |
| O10 two people in a line | -- | ok 38 | ok 37 | – |
| O11 box on the goal (impossible) | waits | waits | waits | – |
| O12 corridor blocked (impossible) | waits | waits | waits | – |
| **total OK** | **27/34** | 26/34 | **28/34** | 6/9 subset |

All other scenarios (straight U-turns, glass doors, lab end, lane change, long drives, box centre, slalom, 1.1 m gap, box near wall, chair) are OK in every variant, with times within ±6 s.

**Hidden weak spot found (15:16):**
- When the PC was busy, one "clear costmap" request inside the behavior tree took longer than `bt_navigator default_server_timeout: 20` ms. The whole goal then failed ("Goal failed"), even though the tree is built to retry forever.
- Seen in 2 of 77 runs.
- On the NUC the same can happen under CPU load.
- Possible fix (not tested yet): a timeout of 100–200 ms, and/or `ForceSuccess` around the clear-costmap steps.

**Results 15:25 — the forward escape solves the left-wall traps (sim):**

| scenario | V1 | V6 back-up 0.4 | V7 V1 + forward escape | V8 V7 but spin threshold kept 0.785 |
|---|---|---|---|---|
| U06 real 13:33 left-wall stuck | -- | (start failed) | **ok 51 b1** | **ok 57 b2** |
| U07 0.6 m from left wall, nose to it | -- | -- | **ok 44 b2** | **ok 37 b1** |
| U12 10 cm from left wall | -- | -- | (timeout-killed) | **ok 72 b3** |
| U13 10 cm from right wall | -- | ok 84 | ok 85 | ok 118 |
| O07 two staggered boxes | -- | ok 80 | -- | ok 81 |
| C02 / C04 / O05 | ok 31 / 29 / 49 | ok 30 / – / 43 | – | ok 30 / 54 / 54 |
| O10 two people | ok 38 | – | – | (timeout-killed) |

**Forward escape (behavior tree):** when the back-up is refused (wall behind the tail), drive **straight ahead 0.4 m** at 0.1 m/s, up to 3× per goal, then plan again. The nose already points away from the wall, so this gives the tail room to swing. It is the student's "go forward and take a turn right".

**Settings round W (started 15:25)**, all 34 scenarios, max 6 in parallel (the PC was overloaded before: load 44 on 16 cores):
- **W1** = V8 + back-up 0.4 m + Nav2 reply timeout 200 ms
- **W2** = V8 + back-up 0.8 m + timeout 200 ms

**Results 15:39 — full matrix, final candidates** (sim, 34 scenarios, max 6 in parallel):

| | base (robot now) | V3 | **W2** | W1 |
|---|---|---|---|---|
| total OK | 27/34 | 28/34 | **31/34** | 29/34 |
| U06 real 13:33 left-wall stuck | -- | -- | **ok 50 b1** | ok 49 b1 |
| U07 facing the left wall | -- | -- | **ok 38 b1** | ok 38 b1 |
| U12 10 cm from left wall | ok 44 b2 | -- | **ok 71 b3** | -- |
| U13 10 cm from right wall | -- | ok 46 b2 | **ok 67 b3** | ok 75 b6 |
| C02 diagonal | ok 98 b3 | ok 51 b1 | **ok 30** | ok 30 |
| O10 two people in a line | -- | ok 37 | **ok 40** | ok 45 |
| O06 box next to the left wall | ok 28 | ok 34 | ok 30 | -- |
| O07 two staggered boxes (0.95 m gap) | -- | -- | -- (V8 ok 81) | -- |
| O11 / O12 impossible on purpose | waits | waits | waits | waits |

- W2 = **forward escape** + obstacle set (no stop while turning on the spot, side stop zone ±0.35 instead of ±0.40, wider forward slow-down zone ±0.65, planner rotation_penalty 1.0) + **Nav2 reply timeout 200 ms**. Back-up stays 0.8 m and the spin threshold stays 0.785.
- W1 (back-up 0.4 m) is worse than W2 (box next to the left wall failed, U12 failed) → **keep the 0.8 m back-up**.
- No scenario is worse in W2 than base by more than a few seconds, except:
  - U12: 44 → 71 s
  - C04 goal beside: 51 → 60 s
  - O05 person 0.8 m ahead: 69 → 70 s
- All other times are within ±8 s.
- Running next: W2 repeated twice on the 9 hard cases (repeatability), and W3 = W2 *without* "no stop while turning on the spot" (that change relaxes a safety stop, so test whether it is needed).

**Repeatability 15:52** — W2 run 3× on the 9 hard cases:
- 8 of 9 OK in all three runs, no timeout-killed runs:
  - U06: 50 / 57 / 57 s
  - U07: 38 / 37 / 38
  - U12: 71 / 72 / 71
  - U13: 67 / 83 / 79
  - C04: 60 / 54 / 57
  - O05: 70 / 47 / 47
  - O06: 30 / 31 / 30
  - O10: 40 / 37 / 47
- O07 (two staggered boxes, 0.95 m gap beside the wall) failed in all three W2 runs. It passed once in V8 (81 s). The robot keeps choosing the narrow wall-side gap → remaining limit.
- W3 (W2 without "no stop while turning on the spot"), full 34 scenarios (finished ~16:05): **30/34**. The ONLY difference to W2 (31/34) is U13 (10 cm from the right wall): W2 ok 67 s → W3 stuck. So that change is needed for exactly this case and changes nothing else.

---

## N4 — W2 applied to the robot files (approved by the student ~15:55)

**Backup first:** `direction_test/backup_2026-12-13_nav/` holds the originals (= git `6ec7b0a`), plus MD5SUMS and README.txt with the restore steps.
- Original md5: params `c5d9c2dc…`, tree `6d6145cf…`.
- New md5: params `7e6805e6…`, tree `80d185fd…`.

**Changes:**

| File:line | Before | After | Why (sim evidence, N3) |
|---|---|---|---|
| `behavior_trees/navigate_to_pose_no_spin.xml` (after the BackUp) | back-up refused → wait 5 s | back-up refused → **drive straight ahead 0.4 m at 0.1 m/s** (≤ 3× per goal) → re-plan | left-wall U-turn (13:33 copy): stuck → 50/57/57 s; facing the wall: stuck → 37–38 s |
| `config/nav2_params.yaml:15` `default_server_timeout` | 20 ms | 200 ms | one slow reply under CPU load failed the whole goal (2 of 77 runs) |
| `config/nav2_params.yaml:165` `rotation_penalty` (planner) | 5.0 (default) | 1.0 | diagonal 98 → 30 s; goal beside 51 → 29 s |
| `config/nav2_params.yaml:182-184` behavior plugins | spin, backup, wait | + `drive_on_heading` | needed by the forward escape |
| `config/nav2_params.yaml:281` SlowdownZone forward width | ±0.50 m | ±0.65 m | slow down earlier for things beside the path |
| `config/nav2_params.yaml:300-306` StopZone `spin` polygon | (none) | no stop-zone stop while turning on the spot (\|v\| ≤ 0.02 m/s) | without it the U-turn 10 cm from the right wall got stuck again (W3); the controller's footprint check still guards the spin |
| `config/nav2_params.yaml:308/314/320` StopZone sides | ±0.40 m | ±0.35 m | robot is ±0.30: stops for things 5 cm beside it (was 10 cm), passes closer; two people in a line: stuck → 37–47 s |

**Checks:**
- Both edited files are identical in content (comments ignored) to the files tested as W2 in the simulator.
- `colcon build --packages-select sabby_nav` on the laptop OK; installed files = src (md5).

**Next:**
1. Student commits/pushes; NUC `git pull` + build + restart navigation.
2. Real tests:
   - U-turn starting 0.5 m from the left wall (the 13:33 case)
   - box in the middle
   - person stepping in
   - long straight drive

   Watch the robot pass obstacles at ≥ 15 cm and stop when needed.

---

## N5 — First robot drives with W2 (16:06–16:13) and the "wrong-way spin"

**Start-up (~16:00):**
- Nav2 failed to start because it was launched 0.5 s before the pose was set in RViz ("map" frame missing).
- After a restart it was fine. Lesson: set the pose first, then start nav.
- The pose was re-set by hand. Scan check: 46 % on walls, no clear better shift.

**Drive 1 (16:06), goal (19.16, 2.58):**
- That goal puts the robot's side 1 cm from the left wall → planner "no valid path" (twice) → recovery backed up 0.8 m ("it came back first").
- During the back-up a new goal (16.78, 1.88) was sent. The back-up reached the lab-end wall and was refused.
- **The forward escape drove 0.4 m forward, as designed**, then the robot planned and reached the goal (≈ 30 s).

**Zig-zag on drive 1:**
- The heading went left +30°, right −6°, left +30° (relative to the corridor).
- Simulator replay of the same start and goal: the OLD settings (before W2) zig-zag the same way (+21 / −10 / +27°). So W2 did not cause it.
- Cause: the Lattice planner (since 12-12) has only 16 directions, the corridor is 6.8° off them, and the goal was 0.8 m to the side.
- Tried in the simulator, neither fixes it:
  - longer look-ahead 1.0 m: S stays, 33 → 24 s
  - arrow along the corridor: S stays
- Real fix for later: rotate the map so the corridor is the planner's 0° direction.

**Drive 2 (16:12): stuck next to the left wall:**
1. The previous goal had parked the robot with its left side **14 cm** from the left wall.
2. U-turn goal back to the lab end. The planner planned a **left (counter-clockwise)** spin, which is safe: the tail swings away from the wall.
3. The controller (RPP) spun **right (clockwise)**. It turns toward its look-ahead point 0.6 m behind it, and that point lay 1–4 cm to the right.
4. Spinning right swings the tail into the left wall → "collision ahead".
5. Back-up: 0.24 m with **−4.2° (odometry: −17°/m; the 16:06 back-up −10°/m)** → tail closer to the wall.
6. Forward escape refused: the outline already touched the wall (3 cm left).
7. Only "wait" was left → stuck. Freed by joystick.

**Simulator reproduction:**
- Same start/goal, reverse drift −0.027 rad/s (= −17°/m at 0.09 m/s).
- Start heading 2° (map): RPP spins clockwise → **stuck**, like the robot.
- Start heading 5° / 11° / 14°: RPP spins counter-clockwise → ok in 58 s.
- → Luck (a few degrees) decides the spin direction, and the spin direction decides stuck or not.

**Fix candidates (behavior tree only):** collision-checked Nav2 `Spin` of 0.8 rad (46°), first left, if refused right, at most 2× per goal.

| variant | stuck case (2°) | normal case (5°) |
|---|---|---|
| W2 (robot now) | stuck | ok 58 s |
| S1: spin before the back-up | ok 72 s | ok 80 s (needless spins) |
| **S2: spin only when the back-up is refused** | **ok 82 s** | **ok 59 s** |

Running: S2 on the full 34-scenario matrix, plus wall checks (repeat, 0°, −3°, mirrored right-wall starts).

**CORRECTION 16:35 (after looking at where each run ended):**
- The simulator "2° = stuck like the robot" run did **not** get stuck at the start. It spun clockwise, got out, and **got stuck 0.7 m before the goal**.
- The goal (11.21, 1.54) is itself 11 cm from the left wall (the same goal the robot had at 16:12).
- So the simulator has not reproduced the real start-side stuck. The real robot's corner came to 3 cm. Possible extra causes not in the simulator: AMCL offset (the 16:00 pose check suggested 10–20 cm), and the forward escape at 0.1 m/s turning −2.8° in 2.4 cm (one wheel starts first).

| run (start 14 cm from the left wall, goal 11 cm from a wall) | W2 (robot now) | S2 |
|---|---|---|
| start heading 2° | stuck near the goal | ok 82 s / stuck near the goal |
| start heading 0° | stuck near the goal | stuck near the goal |
| start heading −3° | – | ok 61 s |
| start heading 5° | ok 58 s | ok 59 s |
| start heading 11° / 14° | ok 58 / 59 s | – |
| mirrored at the right wall, ±5° | stuck / stuck | stuck / stuck |

- → S2 is **not** a reliable fix. Not proposed for the robot.
- Main finding: **goals with the robot's side ≤ 15 cm from a wall** fail often in the simulator: the final approach is blocked by the stop zone / collision checks.
- The real 16:12 chain started with exactly such a goal: the previous goal parked the robot 14 cm from the wall.

## N6 — 2026-12-13 16:40 robot test: straight back-up / forward-escape drift (fix C + D measurement)
Tool: direction_test/reverse_trim/drift_test.py (Nav2's own BackUp / DriveOnHeading actions, no goal running). Robot at corridor middle (along 1.94 m, side -0.01 m).
Commanded angular was exactly 0.000 at nav / smooth / phys (nav_probe_1213_W2.log), so the turning comes from the drive, not from Nav2.
| step | odom dist | heading change | deg/m (whole move) | deg/m after first 0.10 m |
|---|---|---|---|---|
| back 0.09 | 0.637 | -1.07 | -1.7 | -2.6 |
| fwd 0.10 | 0.647 | -8.30 | -12.8 | -11.7 |
| back 0.09 | 0.634 | -4.59 | -7.2 | -11.7 |
| fwd 0.15 | 0.674 | -6.85 | -10.2 | -9.4 |
| back 0.15 | 0.648 | -3.91 | -6.0 | -9.3 |
| fwd 0.15 | 0.691 | -8.05 | -11.6 | -11.9 |
| back 0.20 | 0.650 | -5.24 | -8.1 | -12.2 |
| fwd 0.10 | 0.641 | -12.33 | -19.2 | -19.1 |
All clockwise, in BOTH directions (roughly a constant -0.01..-0.03 rad/s). Back-ups start with +1 deg counter-clockwise in the first 5 cm, then turn clockwise.
Conclusion: a backward-only trim (cmdv_mapper left/right_gain_back) cannot fix the forward escape, and changing the forward trim would spoil 0.24 m/s straight driving (12-12 trims).
Proposed instead (NOT applied, waiting for the student's yes): "heading hold" in twist_to_duty: while the request is dead straight (angular exactly 0), steer back to the start heading (gain 2.0, max 0.15 rad/s).
Draft + tests: direction_test/heading_hold/ (22/22 unit tests pass; full diff heading_hold.diff). SIM end-to-end (draft node + fake robot with -0.025 rad/s bias): hold off -15.9 / -14.3 / -9.6 deg/m, hold on -1.1 / -1.2 / -1.2 deg/m. Sim only, robot test still to do.
D (escape 0.10 -> 0.15 m/s): measured 0.15: -10.2 / -11.6 deg/m vs 0.10: -12.8 / -19.2 deg/m, and 0.4 m in ~2.7 s instead of 4 s. Modest gain; not applied yet.

## N7 — 2026-12-13 ~17:50 fix B "goal keeper" (SIM ONLY, nothing on the robot yet)
Idea: RViz goal -> goal_keeper -> bt_navigator. Same arrow direction; if the robot could not turn on the spot at the clicked place,
move the goal to the NEAREST place (<= 1 m, 5 cm grid) where its centre is >= 0.581 m (turning circle of the rear corners) + 0.10 m
(AMCL was 10-20 cm off on 13 Dec) from any wall of /clean_map; else outline >= 0.25 m (0.28 passed in every sim); else clearest place.
Draft: direction_test/goal_keeper/ (goal_core.py, goal_keeper.py, test_goal_core.py 8/8 pass, check_goals.py, run_wiring.sh).
Clearance of goals on the real map (outline = gap robot outline <-> wall):
| goal | outline gap | centre gap | goal keeper |
|---|---|---|---|
| 16:06 first goal (19.16, 2.58) | 0.00 | 0.29 | moved 0.40 m |
| 16:12 U-turn goal (11.21, 1.54) | 0.08 | 0.39 | moved 0.30 m -> (11.21, 1.24) |
| mirrored (11.47, -0.628) | 0.08 | 0.42 | moved 0.30 m -> (11.47, -0.33) |
| sim scenarios C01 / C02 / U15 | 0.28 / 0.28 / 0.38 | 0.62 / 0.58 / 0.68 | moved 0.10 / 0.15 / 0.05 m |
| other 31 sim scenario goals | >= 0.47 | >= 0.78 | unchanged |
Sim wall cases (start 8-14 cm from the wall, reverse drift -0.027 rad/s), goal moved as above:
| start | W2 with the clicked goal (N5) | W2 + goal keeper | W2 + goal keeper + D (escape 0.15 m/s) |
|---|---|---|---|
| heading 0 deg | stuck | ok 66 s | ok 54 s |
| heading 2 deg | stuck | ok 80 s | ok 65 s |
| heading 5 deg | ok 58 s | ok 69 s | ok 59 s |
| right wall +5 deg | stuck | ok 49 s | ok 51 s |
| right wall -5 deg | stuck | ok 107 s | ok 98 s |
10/10 reached (final miss 0.14-0.16 m). Logs: direction_test/nav_matrix/logs/RW1612__GK_*.log (run_GK.sh, bt_D_fwd015.xml).
Wiring test (sim, run_wiring.sh wire2): fake RViz /goal_pose (11.21, 1.54) -> goal_keeper 'moved 0.30 m to (11.21, 1.24)' -> bt_navigator (remapped to /goal_pose_checked) 'Begin navigating ... to (11.21, 1.24)' -> SUCCEEDED 38 s, final (11.35, 1.24). (wire1 failed: my test launch replaced PYTHONPATH -> goal_keeper could not import rclpy -> Nav2 got no goal, robot stayed.)
Robot changes prepared (NOT applied): direction_test/goal_keeper/goal_keeper_robot.diff; originals in direction_test/backup_2026-12-13_BCD/.

## N8 — 2026-12-13 ~17:47 B3 tool fix: costmap_check.py LOCAL lane ignored real walls
direction_test/tools/costmap_check.py (listen-only; original kept as costmap_check_orig_20261213.py).
Problem found in a sim lane: robot 13 cm from the wall -> LOCAL "fake marks" 17/13/8 = the wall itself (lane box is +-0.6 m wide).
Fix: count lane cells only where the saved map has no wall within 0.35 m (same rule as the GLOBAL column).
Sim check after the fix: lane 151 near the wall 0 of 6 s with marks. Copied to the NUC as /var/tmp/costmap_check.py.

## N9 — 2026-12-13 ~18:05 B3 run 1 result + decision: costmap marks are KEPT (no forgetting)
B3 run 1 (17:49-18:01, costmap_check_1213_B3.log + nav_probe_1213_B3.log on the NUC): driving-lane marks in 28 of 686 s;
27 s = the student in front of the robot (17:51, 17:54, 17:57, confirmed), 1 s (17:59:09, 1 cell) unexplained.
Global marks: student positions (9 m, 20.7 m), black adapter at the left wall ~13-14 m (real), 15.1 m (nothing there; cleared by itself).
Student observation: obstacle marks stay after the robot has passed. Measured: student's mark at 9 m (17:57) still there 18:01:50.
Cause: the camera only erases what it looks at again (raytrace <= 5 m, nav2_params.yaml:143); it looks forward only.
Options shown: A forget global marks > 4 m away every 2 s / B STVL decaying layer / C no obstacles in the global map.
DECISION (student): keep as it is - a remembered box is the only protection behind the robot (back-up / turning). Nothing changed.
Side finding (Nav2 jazzy clear_costmap_service.cpp): reset_distance = FULL side of the kept square, so the BT's recovery clears
(navigate_to_pose_no_spin.xml:41,46,53,54, reset_distance 3.0) keep +-1.5 m, not "3 m" as the comment at line 7 says. Left unchanged (student).

## N10 — 2026-12-13 18:12-18:27 B3 run 2/3: CAMERA GHOSTS AT THE GLASS DOORS are back (since 400P)
Run 2 (costmaps cleared 18:12:14, student at the lab end): 18:13:37.6 collision monitor "Robot to stop due to StopZone polygon"
(>= 30 scan points) at along ~17.8 m, middle, nobody there, nothing on the floor (student checked) -> planner swerved 0.5 m left.
Run 3 (shuttle 12 <-> 21 m) with direction_test/tools/fake_catcher.py (depth images 1.5 s before / 0.5 s after each stop/slow):
11 events 18:22:53-18:26:37, ALL with the robot facing the glass doors (along 17.6-21.7, heading -5..+23 deg).
Ghost pixels: a thin horizontal stripe in the /scan rows at 0.31-0.55 m (8 of 11 at 0.31-0.33 m = the closest depth the
camera can measure at 400P = stereo mismatch), real scene there 1.9-3.7 m. The ghost moves WITH the robot when it backs up.
Cause chain: 12-06 depth cameras 720P -> 400P (closer range) ; the 11-28 glass-door fix (V3: conf 200 + brightness filter,
false STOPs 10/min -> 0) was tuned at 720P and "glass doors NOT re-checked at 400P" (memory note 12-06).
Files: direction_test/fakes_1213/ (5 events copied + fakes_depth.png), NUC /var/tmp/fakes_1213/ (11 events).
Other marks: adapter = phone charger in a wall socket ~0.4 m high (left side, ~13 m); fire extinguishers right side ~3-4 m.

## N11 — 2026-12-13 18:33-19:05 camera A/B at the glass doors, 400P (fix for N10 ghosts)
Tool: direction_test/camera_test/camera_ab.py (listen-only; now stops early via /var/tmp/camera_ab_stop). Each variant = ONE change
to sabby_robby/config/oak_rgbd_params.yaml, started with `oak_params:=direction_test/camera_test/V*_400P_*.yaml` (robot files untouched).
Standing 3 m before the doors (V4 current): 0 ghosts in 60 s -> ghosts need MOTION (staircase behind the glass = repeating
horizontal step edges exactly in the /scan rows; whether the stereo matcher slips depends on distance).
Ghost test = student drives the joystick toward the doors (to 1.5 m) and back 5 m, twice, standing behind the robot; count of
/scan frames that would trigger the safety STOP (>= 30 points in 0.17-0.95 m, +-0.40 m) / SLOW (>= 40 in 0.17-1.5 m, +-0.5 m):
| variant | change | ghost drive: STOP / SLOW frames (max points) | person |
|---|---|---|---|
| V4 (current) | - | 37 / 29 (171), 300 s window | (seen in run 1) |
| V5 | speckle filter ON | 123 / 153 (180) - worse | not tested |
| V6 | stereo confidence 200 -> 150 | 25 / 14 (86), 99 s drive | FAIL: student 1 m ahead = max 27 points (< 30, would NOT stop) |
| V7 | V5 + V6 | not tested (both parts failed) | - |
| **V8** | **closest depth 300 -> 400 mm** | **0 / 0 (max 16), 111 s drive** | **1.14 m from centre: 201 pts (SLOW 100 %); ~0.5 m from front: STOP in 148/148 frames (max 394)** |
| V9 | extended disparity ON | not tested (V8 passed) | - |
Caveats: one drive per variant, joystick speed (~0.24 m/s) - Nav2 at 0.4 m/s past the doors still to verify. V8 trade-off: the camera
sees nothing closer than 0.40 m from the lens (was 0.30 m).
(The 45 s PERSON phases of V6/V8 showed ~0: they opened the moment the drive ended, student not yet in place; replaced by 10 s readings.)

## N12 — 2026-12-13 19:12-19:20 scan rates (user: "it was dropping after 13 mins earlier") + scan_cleaner runs at 15.7/s
Listen-only watcher /var/tmp/scan_rate_watch.py on the NUC (10 s windows, 4 h, log /var/tmp/scan_rate_1213.log; alert
/scan_raw or /scan < 18/s, /scan_costmap < 13/s). With V8 loaded: /scan_raw 19.97/s, /scan 19.79-20.0/s.
FOUND: /scan_costmap (scan_cleaner output, the costmaps' input) only 15.6/s. Not new: its own 30 s reports in ~/.ros/log
show 13.9-16.7/s mean every hour since 12-11 (e.g. 18:00 today 15.4/s). The collision monitor (safety) reads /scan = 20/s.
Cause (timed with a listen-only copy of the same code): scan_cleaner.py:142 asks the odom pose at the scan time with
Duration(seconds=0.05); in rclpy that wait never succeeds -> 0 % exact poses, every scan waits ~62 ms -> max ~16/s.
Same lookup with timeout 0: exact pose found 89 % (rest = latest, as now), 1.0 ms per scan, 20.2/s handled.
(scan stamp is 33 ms older than the newest odom TF, odom TF 9-10/s -> the exact time is already in the buffer.)

## N13 — 2026-12-13 ~19:20-19:30 APPLIED (user: "yes do all three"): scan_cleaner no-wait + V8 camera + B/C/D
Backups: direction_test/backup_2026-12-13_cleaner_V8/ (scan_cleaner.py, oak_rgbd_params.yaml) + backup_2026-12-13_BCD/
(MD5-verified unchanged before the copy). Changes (laptop, not yet on the NUC):
 - sabby_nav/scan_cleaner.py:143 pose lookup Duration 0.05 -> 0.0 (N12)
 - sabby_robby/config/oak_rgbd_params.yaml i_threshold_filter_min_range 300 -> 400 (N11 V8)
 - B goal_keeper: sabby_nav/goal_core.py + goal_keeper.py + test/test_goal_core.py; navigation.launch.py (bt_navigator
   goal_pose -> /goal_pose_checked + goal_keeper node); setup.py entry; package.xml exec_depend python3-scipy
 - C heading hold: duty_model.py (HeadingHold), twist_to_duty.py (uses /odom yaw), twist_to_duty.yaml gain 2.0 max 0.15
 - D navigate_to_pose_no_spin.xml DriveOnHeading speed 0.1 -> 0.15
Checks: pytest sabby_nav 30/30; colcon build sabby_nav sabby_robby OK (laptop); installed files carry all changes;
goal_keeper, scan_cleaner, twist_to_duty start from the install (isolated domain), heading_hold_gain 2.0 loaded from yaml.
Robot checks still to do: /scan_costmap ~20/s; door shuttle at 0.4 m/s (V8 ghosts); drift_test (target +-3 deg/m);
near-wall goal moved + spin-safe.

## N14 — 2026-12-13 19:31-19:35 door shuttle at Nav2 speed after dc409b1 (V8 camera + cleaner fix + B/C/D live)
Live check 19:27: oak min_range 400, /scan_costmap 19.3-20.0/s (was 15.6), heading_hold 2.0/0.15, goal_keeper in the goal path
(/goal_pose -> goal_keeper -> /goal_pose_checked -> bt_navigator), BT forward escape 0.15. Pose set by the student at along 18.42.
6 goals sent like RViz (direction_test door_shuttle.py): B = along 22.0 mid facing doors (~1.8 m before the glass), A = 14.0 facing lab end.
| leg | result | s | final along / side / heading error |
| 1 B | OK | 15 | 21.93 / +0.11 / -20 deg (outside +-14: unexplained, probe started after) |
| 2 A | OK | 35 | 14.14 / -0.02 / -3 |  3 B OK 31 21.87/+0.01/-1 | 4 A OK 33 14.13/-0.08/+7 | 5 B OK 31 21.86/-0.01/+4 | 6 A OK 35 14.14/+0.00/-6 |
Glass-door ghosts: 0 STOP / 0 SLOW on 3 drives toward the doors (V4 run 3: 11 false events in 4 min).
3 SLOWDOWN events (fakes_1213b) = the RIGHT WALL while turning on the spot at B (robot yaw -93..-132 deg vs corridor,
points 1.30-1.50 m ahead, 48-139 points) -> real, correct. goal_keeper: all 6 mid-corridor goals passed unchanged.
Scan rates during the run: /scan_raw, /scan, /scan_costmap >= 19.9/s.

## N15 — 2026-12-13 19:38-19:41 C (heading hold) robot test: PASS
Tool direction_test/heading_hold/drift_test2.py (Nav2 BackUp / DriveOnHeading, 1.5 m steps, robot at along ~14 facing the lab end).
Heading measured 3 ways because heading hold steers with /odom itself: odom, AMCL (map TF), CAMERA = floor-tile vanishing point
(heading_hold/vp_heading.py, no odometry; at A it read -5.6 deg vs AMCL -5.8 deg). Run 1 crashed before moving (TF lookup timeout,
same rclpy wait problem as N12) -> lookup without timeout + retry.
| step | before C (16:40, odom) | odom | CAMERA | AMCL  [deg/m] |
| fwd 1.5 @0.10 | -12.8 / -19.2 | -0.4 | -2.1 | -3.2 |
| back 1.5 @0.09 | -1.7 / -7.2 | -0.3 | +1.0 | +2.2 |
| fwd 1.5 @0.15 | -10.2 / -11.6 | +0.1 | -1.0 | -3.7 |
| back 1.5 @0.15 | -6.0 | +0.2 | +0.9 | +2.8 |
| back 1.5 @0.20 | -8.1 | -0.3 | +1.2 | +2.4 |
| fwd 1.5 @0.15 | - | -0.6 | -2.0 | -0.4 |
Camera within +-2.1 deg/m on every step (target +-3). Remaining real drift: forward ~1-2 deg/m clockwise, backward ~1 deg/m
counter-clockwise while odom says ~0 -> sign flips with direction = small left/right wheel-size error in the odometry (~1 %);
heading hold cannot see it. Not changed (would affect AMCL and all odometry users).

## N16 — 2026-12-13 19:42-19:46 B (goal keeper) robot test: PASS  + AMCL heading finding
4 goals sent like RViz (gk_test.py). Predicted offline with the same code/map, robot result:
| goal (clicked) | keeper sent (predicted) | Nav2 | robot parked (AMCL) |
| G1 along 10 side +1.40 (outline in the LEFT wall) face lab end | side +0.78, moved 0.63 m (same) | OK 19 s | side +0.73, heading err 19 deg* |
| G2 same spot face doors (turn 180 on the spot 0.77 m from the wall) | side +0.78 (same) | OK 10 s | side +0.76, err 19 deg*; no stop/scrape/back-up |
| G3 along 10 side -1.40 (RIGHT wall) face lab end | side -0.79, moved 0.61 m (same) | OK 31 s | side -0.77, err 3 deg |
| G4 along 12 middle face doors | unchanged (same) | OK 18 s | side -0.03, err 14 deg (AMCL) / 6.4 deg (CAMERA) |
Slow-downs (5): walls seen while turning/parking near a wall (3), one object 0.34 m off the left wall at along ~11.1 (student?), none fake.
*AMCL HEADING: at G4 AMCL said -14 at arrival, -11.1 at standstill 30 s later; camera vanishing point (33/38 lines, 0.7 px) said
-6.4 -> AMCL heading off by ~5 deg. AMCL sigma yaw 6 deg, along 0.6 m; /scan_raw saw only 14 wall beams (3.5-3.7 m, one wall):
the camera sees the side walls only between ~2.8 m (57 deg FOV) and 4 m (range_max). At A (after the shuttle) AMCL and camera
agreed (-5.8 vs -5.6). So the ~19 deg goal headings (B leg 1, G1, G2) are probably mostly AMCL heading error, not the robot.

## N17 — 2026-12-13 19:49-19:55 AMCL wall points beyond 4 m (listen-only measurement at G4, robot still)
Test camera file direction_test/camera_test/V10_400P_min400_max6000.yaml (= robot config, only i_threshold_filter_max_range
4000 -> 6000) + temporary 2nd converter claude_test_scan6m -> /scan_amcl_test (range_max 6.0, else = robot converter).
Tool camera_test/range_test.py: all points of 15 s pooled, fitted to the saved map walls (side +-0.5 m, heading +-12 deg).
| band | robot /scan_raw (4 m) pts/scan, wall dist | /scan_amcl_test (6 m) |
| 0.3-2.8 | 0 (max 27), 75 cm = stray | same |
| 2.8-4.0 | 21, 15 cm median, 38 % < 10 cm | same |
| 4.0-5.0 | - | 56, 5 cm median, 66 % < 10 cm |
| 5.0-6.0 | - | 116, 10 cm median, 48 % < 10 cm |
Best-fit heading: 4 m -9.1 deg (score 0.37), 6 m -5.6 deg (score 0.52); CAMERA vanishing point -6.5 deg.
Robot /scan_raw identical under V10 (21 pts/scan) -> camera max 6000 alone does not change costmaps / collision monitor.
One spot only (G4, along 11.85, facing the glass doors ~12 m away = beyond 6 m).
Second spot ~20:00, ~3 m before the glass doors, facing them (camera heading +0.7 deg; fit also searches along +-1.5 m):
  robot 4 m scan: 123 pts/scan at 2.8-4 m (= door assembly), fit along 20.20 side +0.24 heading -7.4 deg (score 0.69) -> 8 deg off the camera
  6 m test scan:  +497 pts/scan at 4-5 m (stairs seen THROUGH the glass, not in the map), fit along 19.90 side -0.32 heading +2.0 (score 0.36)
  -> near the doors BOTH are unreliable (4 m fit 8 deg off; 6 m fit side/along disagree by 0.56 m / 0.3 m). Map has only a
     DASHED line at along 24.25 (doors) and at 0.0 (lab end). 6 m for AMCL NOT recommended (through-glass points); test converter stopped.

## N18 — 2026-12-13 20:04-20:14 box/chair run: ROBOT HIT THE CUPBOARD (obstacle vanished from camera + costmap)
Setup: bringup back to normal camera (V8: min 400 / max 4000), loc + nav restarted. AMCL start pose was 1 m short
(user click along 19.26; scan-to-map fit with camera heading +0.6 deg: along 20.25) -> /initialpose x 29.327 y 2.519
yaw 0.1292 (sigma 0.15 m / 3 deg) published 20:07:18 -> AMCL along 20.24 side -0.07 head +0.8, sigma 0.13 m / 2.8 deg.
Obstacles (user): cupboard/box in the middle of the corridor (seen at along ~12.3, side ~+0.3), chair ~5 m before the lab end
(seen along ~5.0-5.6, side ~-0.3). Goal from RViz 20:12:00 (goal_keeper: (11.40, 0.64) = along ~2.2, unchanged).
Loggers: /var/tmp/nav_probe_1213_boxchair.log, /var/tmp/fakes_1213c/ (event_*.npz = 40 depth frames + 60 scans).
Timeline: spin + drive toward the lab end at 0.18-0.4 m/s; 20:12:51 + 20:12:55 STOP (cupboard 0.60 / 0.59 m from robot
centre = 0.44 m from camera); STOP released within 0.2 s each time (points < 30), robot crept on at 0.18 m/s;
front +-25 deg of /scan: 39 beams @0.45 m (20:12:53.0) -> 0 of 1006 beams (20:12:53.8) = cupboard INVISIBLE;
20:12:57-20:13:00 robot accelerated to 0.4 m/s through the cupboard spot -> contact (user: "it collided");
20:13:05 AMCL jump (side 0.36 -> 0.87 -> -0.40, heading 48 deg). Chair passed with ~0.6 m clearance (SLOW only).
Goal cancelled by me at 20:13:50 (robot at along ~2.9, still driving) after the user reported the collision.
CAUSE (measured):
 1. blind zone: camera gives no depth < 0.40 m (oak i_threshold_filter_min_range 400; OAK-D stereo limit at 400P ~0.35 m:
    441 px * 0.075 m / 95 px). Camera sits at the front face -> first ~0.40 m in front of the robot is unseen.
 2. empty = free: scan_cleaner turns empty beams into +inf (nan_to_inf, scan_cleaner.py:21-22,63) and both costmaps
    clear along them (nav2_params.yaml:97/100, :135/:138; raytrace_min_range 0.0 at :105/:144) -> the cupboard mark
    was ERASED once inside the blind zone. Global costmap after the run: cupboard area (along 10.5-14) 0 lethal cells;
    chair area (robot never got close) 17 lethal cells along 5.00-5.35 still there.
 3. collision monitor has no memory: STOP needs >= 30 points; no points in the blind zone -> STOP released.
 V8 (min 300 -> 400) widened the blind zone ~0.35 -> 0.40 m; the erase-on-empty behaviour existed before.
 Camera = plain OAK-D (launch log "Device type: OAK-D") -> no IR dot projector.
Nav2 check: raytraceLine min_length starts the clearing ray at raytrace_min_range from the sensor
(/opt/ros/jazzy/include/nav2_costmap_2d/nav2_costmap_2d/costmap_2d.hpp:443-459); RPP use_collision_detection true,
2.0 s look-ahead (nav2_params.yaml:58-59) -> a kept mark would make RPP refuse to drive into it.
NOTHING CHANGED yet (fix options proposed to the user).

## N19 — 2026-12-13 ~20:25 APPLIED (user: "ok do it"): costmap clearing starts 0.6 m from the camera
nav2_params.yaml:105 (local) and :144 (global) obstacle_layer scan raytrace_min_range 0.0 -> 0.6 (marking unchanged,
obstacle_min_range 0.0). Backup: direction_test/backup_2026-12-13_raytrace/ (laptop + NUC, md5 7e6805e6...; new file
md5 93068889...). Plain colcon build --packages-select sabby_nav on NUC + laptop; NUC install file carries 0.6 on both lines.
Live after the user restarts nav. Test plan: standstill mark check, then Nav2 goals through the chair and cupboard spots;
pass = obstacle cells stay in the costmap the whole approach and the robot never touches anything.

## N20 — 2026-12-13 20:25-20:31 first drives with raytrace_min_range 0.6 (user sent goals from RViz; I only watched)
Loggers: /var/tmp/cm_watch_1213.log (lethal cells per region, local+global, + footprint gap), nav_probe_1213_raytrace.log,
fakes_1213d/ (events + stuck_depth.png + topdown.png).
Goal 1 20:25:58 (along ~19, past chair + cupboard): SUCCEEDED 20:27:04. Chair passed at gap ~0.9 m; cupboard marked from
20:26:29 (10-11 cells, along 11.8-12.1, side -0.3..0.0), stayed marked while passing at footprint gap 0.50 m. 3 slow, 0 stop.
Goal 2 20:27:45 (along ~2.8, back to the lab end): cupboard passed again at gap 0.41-0.50 m with marks KEPT (local 8 cells
steady) -> the N19 fix works for the cupboard. Then STUCK near the chair (along 7.7-9.2) 20:28:50-20:30:51: RPP "detected
collision ahead" -> "Controller patience exceeded" -> 6 back-ups (20:28:28 ... 20:30:24), 5 STOPs (robot turned toward
walls / chair at 0.57-0.81 m); global costmap cleared by the BT recovery at 20:28:54 (cupboard 10 -> 0 cells).
User stopped nav 20:30:51 ("cannot even pass a simple gap between chair and a wall").
KEY: AMCL jumps (sideways moves impossible for wheels, >5 cm per 0.1 s): goal 1: 0; goal 2 up to the cupboard: 0;
stuck part: 27 jumps, biggest 2.27 m (20:29:13), total 6.74 m. "Chair" marks smeared over along 5.25-7.27,
side -1.09..+0.70 (global, 62 cells at 20:29:06) -> the gap looked closed. AMCL motion noise alpha1-5 not set (Nav2
defaults 0.2). Not yet known: physical chair position and gap width (asked the user).

## N21 — 2026-12-13 20:41-20:43 spin test (user: "ready"): 2 x 360 deg on the spot, Nav2 Spin, along ~7.6 facing the doors
Tool /var/tmp/spin_test.py (logs /var/tmp/spin_1213_ccw.log, spin_1213_cw.log), camera vanishing point before/after.
| | turn 1 left (+360) | turn 2 right (-360) |
| odometry turned | +363.8 deg | -363.2 deg |
| camera: really turned | +356.2 deg (+1.72 -> -2.11) | -351.4 deg (-2.11 -> +6.51) |
| odometry error | +7.6 deg = 2.1 % too much | +11.8 deg = 3.4 % too much |
| wheels: robot centre moved | 0.018 m (max 0.020) | 0.010 m (max 0.058) |
| AMCL: robot centre moved | 0.683 m (max 0.700) | 0.771 m (max 0.875) |
| AMCL turned | +361.1 deg | -356.1 deg |
Both SUCCEEDED (24.5 s / 27.0 s), no STOP/SLOW. -> wheels hold position to 1-6 cm per full turn; AMCL loses 0.7-0.9 m
per turn in OPEN corridor (= the chair-run jumps, N20). AMCL alpha1-4 unset = Nav2 default 0.2 (per 0.1 rad step: +-4.5 cm
position, +-2.6 deg; per 360 deg: +-36 cm, +-20 deg). Odometry turning over-reads 2.7 % avg: VEHICLE_TRACK 0.534
(ros2_odometry_estimation/include/node/odometry_estimation_node.h:24, vehicle_models.h:11); ~0.549 would match the camera.

## N22 — 2026-12-13 ~20:50 APPLIED (user: "ok do it"): AMCL wheel-noise alphas from the spin test
nav2_params.yaml amcl (lines 234-239): + alpha1 0.05, alpha2 0.05, alpha3 0.05, alpha4 0.02 (were unset = 0.2).
Basis: alpha1 <- odometry turn error 2.1-3.4 % (N21); alpha2 <- heading drift 2.1 deg/m (N15); alpha3 <- wheel size ~1 %;
alpha4 <- centre moved 1-6 cm per 360 deg (N21). Expected per 360 deg turn: +-11 cm / +-10 deg (was +-36 cm / +-20 deg).
Backup direction_test/backup_2026-12-13_amcl_alpha/ (laptop + NUC, md5 93068889...); new md5 760e3474... on laptop + NUC
src + install. Plain colcon build sabby_nav (NUC + laptop). Live after the user restarts loc.
Test: same 2 x 360 deg spin; pass = AMCL centre moves < 0.15 m per turn (was 0.68 / 0.77); then the chair test again.

## N23 — 2026-12-13 20:54-20:56 spin test REPEAT with the new AMCL alphas (N22): PASS
Spot: near the lab end, facing the doors; start pose = user's RViz pose (along 1.35, sigma 0.48 m / 11.5 deg); camera -0.99 deg.
| | turn 1 left | turn 2 right |
| odometry turned | +365.3 deg | -363.0 deg |
| camera: really turned | +355.8 deg (-0.99 -> -5.22) | -350.6 deg (-5.22 -> +4.22) |
| odometry error | +9.5 deg (2.7 %) | +12.4 deg (3.4 %) |
| wheels: centre moved | 0.025 m | 0.014 m (max 0.056) |
| AMCL: centre moved | 0.218 m (max 0.232) = settling from the 0.48 m click | 0.034 m (max 0.082) |  (before N21: 0.683 / 0.771)
| AMCL turn vs camera | +0.8 deg off | -3.9 deg off |   (before: 4.9 / 4.7 deg off)
After: AMCL along 1.59 side 0.00 heading +2.5 (camera +4.2), sigma 0.08 m / 0.07 m / 2.9 deg (was 0.48 / 0.46 / 11.5).
Lab-end distance check: no straight-ahead returns while facing the lab end (doorway open / > 4 m) -> along not checked independently.
Odometry turning over-read, all 4 turns: +7.6 / +11.8 / +9.5 / +12.4 deg per 360 = 2.9 % mean (VEHICLE_TRACK, option B, not changed).

## N24 — 2026-12-14 00:15-01:19 SIM: close passing / zig-zag (user: "robot takes very long curves, reverses in zig-zag, hits while reversing")
Sim nav_matrix (fake_base_real, robot nav2_params md5 760e3474, robot BT), 3 in parallel. New courses Z1_zigzag15 (boxes 8 +0.4 /
9.5 -0.4 / 11 +0.4) and Z2_zigzag20 (8 / 10 / 12). Variants (direction_test/nav_matrix/params_Z*.yaml, run_Z*.sh):
| | Z0 robot | Z1 lattice 0.5 m | Z2 csf 8 | Z3 Z1+Z2 | Z7 bend | Z5 bend+csf5 | Z6 Z5+lat0.5 | Z7 repeat | Z7 + BackUp 0.3 |
| OK | 10/12 | 11/12 | 11/12 | 10/12 | 12/12 | 11/12 | 11/12 | 14/16 | 15/16 |
| zig-zag 1.5 | FAIL b6 | 194 s b5 | 89 s b2 | 89 s b2 | 53 s b0 | 66 s b1 | 113 s b3 | FAIL b6 | 79 s b3 |
| staggered 1.2 | FAIL b6 | FAIL | FAIL | FAIL | 56 s b1 | FAIL | FAIL | 176 s b5 | 106 s b4 |
Z2 csf 8 passed too close (gaps 0.02-0.13 m, box centre 0.05 m). Z0 stops: next box in the FAR OUTER CORNER of the StopZone turn
polygons (x 0.78-0.95, |y| 0.31-0.35, robot turning AWAY from it). Z7 "bend" = StopZone turn_left points
[[0.80,0.60],[0.80,-0.10],[0.17,-0.35],[0.17,0.35]], turn_right mirrored (nav2_params.yaml:314/320). Zig-zag-type courses total
(O07+Z1+Z2): Z0 23 stops / 12 back-ups / 110 s reversing; Z7 0/1/9 s; Z7 repeat 19/11/53 s (stuck wedged at 62 deg next to box2,
box corner 0.33-0.42 m ahead at the front-right corner, RPP collision-ahead 259); Z7+BackUp 0.3 12/7/26 s, no failure.
Person courses with bend: steps-in / 0.8 m -> STOP 1-2, gaps 0.21-0.35 m (safety kept). O11 box-at-goal fails in ALL variants
(also W2 on 12-13) = old, separate. Sim runs vary a lot run to run (Z7 vs Z7 repeat). Nothing changed on the robot.

## N25 — 2026-12-14 02:06-07:42 SIM overnight (user: "keep testing every possibilities till 8AM", less reversing, pass close, 0.75 m gap must pass)
Laptop simulator only, max 3 sims at once (load 1-4; the 01:51-02:04 runs with 5-6 sims, load 42, were discarded and repeated).
Focus courses: zig-zag O07/Z1/Z2 + user sketch K1 a/b/c + K1 with 0.75 m gap K2 a/b/c. Each option 2-3 rounds. "bend" = N24 Z7 turn
polygons; all options except "robot now" use BackUp 0.3 m (bt_Z4_backup03.xml). Scripts: direction_test/nav_matrix/run_N/O/P2/Q/R.sh,
per-run table N_report.txt.
| option (focus courses) | drives | goal | back-ups | reversing | touch-drives |
| robot now (Z0) | 18 | 10 | 67 | 608 s | 5 |
| bend + BackUp 0.3 (A) | 27 | 20 | 55 | 199 s | 4 |
| A + inflation csf 5.0 both costmaps (Q2) | 27 | 21 | 61 | 223 s | 1 |
| A + RPP collision time 1.0 s | 18 | 14 | 50 | 185 s | 2 |
| A + footprint_padding 0.05 | 18 | 10 | 71 | 230 s | 2 |
| MPPI / MPPI with reverse | 18 / 18 | 8 / 7 | 71 / 79 | 264 / 315 s | 1 / 0 |
| A + shadow 0.30 m behind hits | 18 | 12 | 46 | 164 s | 3 |
| A + StopZone +-0.32 | 18 | 13 | 47 | 177 s | 1 |
| A + RPP lookahead 0.4 | 18 | 12 | 39 | 141 s | 4 (zig-zag 6/6 1 s, but 0.75 gap 0/6) |
| A + padding 0.0 / + local res 0.025 | 18 / 18 | 13 / 11 | 48 / 62 | 180 / 202 s | 2 / 1 |
| A + RPP cost-regulated speed | 18 | 14 | 36 | 132 s | 1 |
Per group, A vs Q2 (csf5): zig-zag 7/9 50 s vs 9/9 40 s; sketch 9/9 8 s vs 9/9 39 s; 0.75 gap 4/9 vs 3/9 (robot now 0/6).
Regression on 42 courses (all 36 old + the 6 sketch courses; "42 old" in the first report was wrong): robot now 35/41 goal, 445 s reversing, 4 touch-drives; A 36/42, 166 s, 1; Q2 39/42, 135 s, 1.
Turn-factor check (fake base TURNF 1.0 instead of 0.75 from 11-29): A 15/18 125 s, robot now 11/18 565 s -> ranking does not depend on it.
0.75 m gap NOT solved in sim: most K2 successes went LEFT of the 15 cm dot (wide side); when lined up for the gap the robot passed 2 of 3
(stuck once 1 cm from the dot, RPP collision-ahead 99). Failure = arrives a few cm off-centre -> collision-ahead -> back-up -> route
flips -> stuck next to the cupboard corner. Earlier csf5 result (K1 1/3) was under overload -> discarded. Nothing changed on the robot.

## N26 — 2026-12-14 ~08:00 APPLIED (user: "yes make all 3 changes"): sim winner Q2 from N25 on the robot config
Backup of originals: direction_test/backup_2026-12-14_bend_backup_csf5/ (nav2_params md5 760e3474, BT md5 3921e077).
1) nav2_params.yaml:314/:320 StopZone turn_left [[0.80,0.60],[0.80,-0.10],[0.17,-0.35],[0.17,0.35]], turn_right mirrored (was +-0.35).
2) navigate_to_pose_no_spin.xml:59 BackUp backup_dist 0.8 -> 0.3.
3) nav2_params.yaml:108/:147 inflation cost_scaling_factor 3.0 -> 5.0 (local + global).
Values now equal the sim file params_Q2_bend_csf5.yaml. Laptop: plain colcon build sabby_nav OK, install md5 = src (params cc23269b,
BT ac9662ea). NUC was off (no ping) -> NOT yet copied/built there. Not yet tested on the real robot.

## N27 — 2026-12-14 08:10-08:25 SIM: regression found after N26 + BackUp 0.5 test
N25 regression detail: tight U-turn starting 0.1 m from a side wall (U12/U13: start side +-1.1, goal behind): robot-now (BackUp 0.8)
passed both (62 s / 98 s, 3 / 5 back-ups); BackUp 0.3 (bend, and bend+csf5) FAILED U12 (and U13 with bend), 6 back-ups, RPP
collision-ahead 454-492, collision-monitor stops 0 -> back-ups too short to make room for the U-turn (likely cause, not proven).
Test BackUp 0.5 (+bend+csf5, bt_T_backup05.xml): U12 2/2 (62-63 s, 4 back-ups), U13 2/2 (84-95 s, 6 back-ups = the limit, borderline).
Focus 1 round: zig-zag 3/3 + sketch 3/3 (1 back-up each group, 6 s), 0.75 gap 2/3 (2 touch-drives). Robot still has BackUp 0.3 (N26).

## N28 — 2026-12-14 08:28-08:49 SIM: BackUp 0.5 (+bend+csf5) on all 42 courses vs BackUp 0.3 (N25 R_Q_csf5)
All 42: 0.3 -> 39 goal, 41 back-ups, 135 s reversing, 1 touch-drive; 0.5 -> 38 goal, 55 back-ups, 303 s, 2 (robot before 0.8: 35/41, 445 s, 4).
Without the 0.75 gap courses (39): 0.3 -> 36 goal, 33 back-ups, 106 s, 0 touches (U12 tight U-turn FAILED); 0.5 -> 37 goal, 39 back-ups, 208 s,
1 touch (O07 first box gap 0.00; O07 was clean in T1_bu05) - U-turns OK. 0.75 gap: 0.3 3/3, 0.5 1/3 (both ~3/9 overall = noise).
Robot NOT changed (still BackUp 0.3 from N26): user's yes was "once the re-run looks good"; reversing doubled -> shown to user first.

## N29 — 2026-12-14 10:30-11:22 SIM: straightened map (user: "map is little tilted, can we make it straight?" -> "B test in sim first")
Copy only: direction_test/straight_map/make_straight_map.py -> my_nav_map_corridor_straight.{pgm,yaml} (rotated -0.1187 rad about
END (9.21,0.20): x = 9.21 + along, y = side; origin [-1.0,-7.75]; walls at y ~ -1.53/+1.48, no holes). Sim copies: scen.py MAPSTRAIGHT=1,
fake_cam_multi_s.py, obst_metrics_s.py, run_sim_s.sh, matrix_s.sh. Config = laptop robot config (bend + csf5 + BackUp 0.3).
| map | focus 27 drives: goal / back-ups / reversing / touches | zig-zag | sketch | 0.75 gap | all 42: goal / reversing / touches |
| tilted (now) | 21 / 61 / 223 s / 1 | 9/9 | 9/9 | 3/9 | 39 / 135 s / 1 |
| straight | 17 / 80 / 299 s / 1 | 7/9 | 9/9 | 1/9 | 37 / 157 s / 3 |
Straight-map failures: O07 staggered 2x (collision-monitor stops 10-16, progress failures 18-19), U06 (collision-ahead 31).
-> no gain in sim, slightly worse. Robot map NOT changed.

## N30 — 2026-12-15 APPLIED (user: "lets increase the joystick speed" -> "same as Nav2"): joystick top speed 0.33 -> 0.40 m/s
ros2_vesc_drv/launch/joy_teleop.launch.py:27 scale_linear x 0.05 -> 0.062 (teleop /cmd_vel linear.x = duty in cmdv_mapper; full stick
duty 0.062 x speed_per_duty 6.50 = 0.40 m/s = Nav2 cruise duty 0.4/6.50 = 0.0615). Turning (scale_angular 0.15) unchanged.
Backup: direction_test/backup_2026-12-15_joy_speed/. Laptop: plain colcon build ros2_vesc_drv OK, install md5 = src (7744713d).
NUC: NOT yet (off) -> copy + build there with N26. Not yet driven.

## N31 — 2026-12-15 NUC updated + git
NUC: N26 (nav2_params, BT) + N30 (joy_teleop) copied from the laptop, plain colcon build sabby_nav ros2_vesc_drv, install md5 = laptop
(cc23269b / ac9662ea / 7744713d); NUC originals in direction_test/backup_2026-12-15_nuc_N26_N30/ (NUC only). Laptop commit 6486e47
pushed to PanchalRoshan/vesc_ws main (user: "yes commit and push"); NUC git reset --hard origin/main (user: "yes do it") after checking
all overlapping files byte-identical -> NUC at 6486e47, 0 modified, its own 19 untracked files kept. Not yet driven with N26/N30.

## N32 — 2026-12-15 17:05-17:27 REAL Nav2 drives with N26/N30 + AMCL loss analysis (bag direction_test/bags/20261215_170528_nav_tests_N26)
User drove ~116 m: 19 m straight goal 51 s (avg 0.37 m/s, side within +-0.5 m, heading +-6 deg) OK; U-turn + back OK; far end with
weaving (+-40 deg) OK but ~80 s of turning near the goal; back OK (3-4 brief stops ~12 m); far end OK; back -> AMCL LOST at along ~12-13
(t=1021-1041 s: heading sd 4 -> 20 deg, side sd 0.07 -> 0.89 m, pose jumped into the right wall, Nav2 stopped). The pose
(13.61,-2.55) seen later was a 2D Pose Estimate click, not AMCL. Along-corridor sd grew 0.09 -> 0.3-0.5 m over the drives.
Scan-vs-map at the AMCL pose (scan_match.py, /scan 2 Hz): outbound (looking down the corridor) only 36-350 beams within 4 m, 18-81 %
on map walls; drives BACK through the test boxes (along 9-14): 50-90 % of beams > 0.3 m from any map wall (box faces seen head-on,
scan_plot.py), 98 % just before the loss. Some points ~0.3 m behind the walls at along 12.6-14.3 (door recesses missing in the clean
map? or heading error - not checked). Nothing changed. Options (user to choose): relocalise at the lab end before each obstacle test;
AMCL likelihood_field_prob + do_beamskip; alpha3 0.05 -> 0.02; later map recesses / EKF. AMCL not in the sim -> test by replaying this bag.

## N33 — 2026-12-15 EKF request (user: "Use the EKF (wheels + radar + camera turn rate) ... lets do this") - readiness check, nothing changed
vesc_driver_node_phase2.launch.py has use_ekf:=true (ekf_node with ekf_phase2.yaml, odometry_estimator publish_tf off), BUT
ekf_phase2.yaml is NOT in the package (src/install, laptop+NUC) - only drafts direction_test/phase2_draft(_v2)/ekf_phase2.yaml
(odom0 /odom, twist0 /radar/twist, imu0 /oak/imu/data, 30 Hz, two_d). Live 18:2x: /radar/twist, /radar/ego_velocity,
/cloud_radar_rawtarget NO data; /oak/imu/data NO data (no imu setting in oak_rgbd_params.yaml); /sensors/imu_left 50 Hz (VESC IMU)
= possible yaw-rate source. Radar low-speed bias (radar/wheels 0.74 @0.2 m/s, 1.00 @0.4) must be handled before fusing radar vx.

## N34 — 2026-12-15 18:30-18:33 EKF sensor check (joystick: still, 1 spin, ~2 m @0.3, ~2 m @0.14; bag 20261215_183039_ekf_sensor_check)
Radar was offline before (NUC enp86s0 NO-CARRIER, ping fail) -> user fixed cable/power -> link UP, raw targets/ego/twist 10 Hz.
Spin (80.7-91.7 s): wheel odom -367.5 deg, AMCL -352.2 deg, VESC gyro z (/sensors/imu_*/raw) -20672 / -20699 "deg" = values are
deg/s labelled rad/s -> /57.3 = -360.8 / -361.2 deg. Standstill gyro z bias +0.113 (L) / -0.403 (R) deg/s (7-24 deg per minute
if not removed), noise 0.07 deg/s. Radar/wheel distance: 0.87 at 0.306 m/s (2.19 m), 0.68 at 0.139 m/s (2.58 m) -> radar reads
low at low speed (same as 12-12: 0.74 @0.2). -> EKF proposal: wheels vx + VESC gyro yaw rate (needs unit fix + bias removal);
radar NOT fused for distance until its low-speed bias is solved. Nothing changed.

## N35 — 2026-12-15 ~18:50 user report: real obstacle tests with N26 done - one box, 1.1 m gap, zig-zag 1.5/1.2 m, sketch course 0.95 m gap
(user: "phase 1 - 2.a 2.b 2.c and 2.d is done"; drives partly in bag 20261215_172728_nav_tests_N26b, not analysed). Open: 0.85/0.75 m gap, person step-in.
(~18:55 user: "e also done" -> 0.85 / 0.75 m gap tests done too, details not reported.)

## N36 — 2026-12-15 ~19:15 EXPERIMENTS with obstacles (user: obstacles are part of the thesis) - pre-run check before baseline 1
Bringup vesc_driver_node_phase2 gui:=false (arm default = baseline, launch :69), loc amcl, nav running. AMCL start pose: along 1.32 m,
side +0.34 m, heading -13.0 deg vs corridor; sd x 0.082 / y 0.111 m, 4.2 deg (last AMCL update 383 s old). Battery 26.3 V (both VESCs).
/scan 19.8 Hz, /radar/twist ~8 Hz. Plan: 15 bags via direction_test/tools/record_run.sh, fixed goal along 16 m (x 25.097 y 2.095),
order B1-3 T1 1-3 IT2 1-3 / IT2 4-5 T1 4-5 B4-5, return by joystick (unrecorded).
Baseline 1 start pose (~19:25): along 0.80 side +0.07 heading +0.1 deg (TF); AMCL sd 0.071/0.082 m, 3.0 deg -> GO given. Start mark for all runs = along ~0.8 m, side ~0, facing down the corridor.
19:1x baseline 1: duplicate recorders (Claude 191506 + user rec 191551) -> Claude's stopped (191506 = standstill only, ignore). Laptop 'ros2 topic pub --once' goal NEVER reached goal_keeper (published after matching only the recorder) -> resend on NUC with -w 2 --keep-alive 2.

## N37 — baseline run 1 (bag 20261215_191551_baseline_run1, goal along 16, obstacle course along ~7-15.5) - tool direction_test/experiments_1215/run_ana.py
SUCCEEDED 79.3 s, along 0.80 -> 15.76 (side +0.02, heading -16 deg); driven 16.42 m (back 0.36); avg 0.19 m/s along; 22.1 s at v>0.30, vmax 0.41.
Obstacles (camera points, plot baseline_run1.png): right ~7.5, centre-left ~8.6, left ~10.3, board left ~11.4, right ~11.1 & ~12.3, right wall 13-14, left wall ~15.5.
35-45 s along 10.4-10.7: dithering turn on the spot (w -0.3 -> +0.4 -> -0.3, 2 re-plans), collision StopZone 0.2 s @41.9 s -> "failed to make progress" @45.5 s (no back-up, re-plan, went on).
65-69 s at along 15.72 (0.32 m before goal, heading -16): cmd v 0.06 -> 0.00, w +0.17..0.25, robot turned only ~0.1-0.16 rad/s -> < 0.5 rad in 5 s ->
"failed to make progress" @69.5 s -> BackUp 0.33 m (3.9 s) -> turn -> reached @79.3 s. Cause (likely, not proven): slow approach (min_approach_linear_velocity 0.05)
+ rotate-to-heading close to goal after the curve from the right side. radar/wheel 0.75 @<0.2, 0.93 @0.2-0.3, 0.97 @>0.3 m/s; slip_ratio (v>0.3) mean +0.093, p95 0.318.
Battery 26.3 -> 26.4 V. AMCL end sd 0.21/0.05 m 3.6 deg. FLC note: FLC ignores slip < 0.33 m/s -> with this course T1/IT2 can act only in ~22 s/run.
User 19:3x: keep goal at 16 m as is (no change), baseline 1 counts -> next run baseline 2.

## N38 — baseline run 2 (bag 20261215_193034_baseline_run2; start along 0.78, AMCL sd along 0.15 - user started without the extra wall turn)
SUCCEEDED 72.6 s, along 0.78 -> 15.82 (side -0.01, heading +1.4); driven 16.21 m (back 0.34); avg 0.207 m/s; 24.3 s at v>0.30.
STOP 9.9 s at along 6.10 (collision StopZone 18.2-28.4 s) -> "failed to make progress" x2 -> BackUp 0.33 m -> went on straight (side 0) -> no stall at the goal this time.
Camera points show a NEW object at along ~6.7-6.9, side +0.4..+0.9 (not seen in run 1, where the robot passed there at side -0.1) -> course changed or person/object in the way? (asked user).
radar/wheel 0.71 @<0.2, 0.89 @0.2-0.3, 0.97 @>0.3; slip (v>0.3) mean +0.062 p95 0.293; battery 26.3 V; AMCL end sd 0.36/0.06 m 2.6 deg.
N38 CORRECTION (user: "everything was as it is nothing changed"): the object at along 6.5-7.1 side +0.3..+1.0 WAS there in run 1 too - seen from
along 3.0-4.2 (35-99 pts/scan, /scan and /scan_raw, region_pts.py); my run-1 plot cut camera points at 2.5 m range -> it was missing (run_ana.py
now plots up to 4.0 m). Beside the robot it leaves the 58 deg FOV. Run 1 passed it at side -0.2 (no stop); run 2 drifted left to side +0.08 at
6.2 (RPP cutting toward the next left turn) -> box 0.45-0.65 m ahead inside the StopZone -> 10 s stop, back-up, then passed at side 0 (~0.1 m gap).
Run 2 is VALID (same course, no person).

## N39 — baseline run 3 (bag 20261215_193627_baseline_run3; start along 0.80 sd 0.12/0.05 m 2.6 deg)
SUCCEEDED 51.8 s CLEAN: no stops, no turning on the spot, no reversing; along 0.76 -> 15.79 (side +0.03, heading +0.2); avg 0.290 m/s; 28.3 s at v>0.30.
Collision: SlowdownZone 18.5-20.5 s and 33.7-34.7 s only. radar/wheel 0.73 @<0.2, 0.85 @0.2-0.3, 0.98 @>0.3; slip (v>0.3) mean +0.048 p95 0.249; 26.3 V.
Round 1 baseline 1-3 DONE (79.3 / 72.6 / 51.8 s). Next: T1 1-3 (bringup arm:=t1; restart loc+nav too, initialpose at start mark x 10.004 y 0.295).

## N40 — T1 run 1 (bag 20261215_194412_t1_run1; full restart arm:=t1 + loc + nav, /initialpose at mark; start sd 0.07/0.07 m 3.0 deg)
SUCCEEDED 61.8 s; along 0.72 -> 15.83; driven 16.07 m (back 0.36); avg 0.245 m/s; 27.3 s at v>0.30. No stops >= 1 s.
Back-up 0.34 m at along 10.63-10.7 side +0.76..+0.91 (robot took the LEFT line between left-wall box ~10.3 and board ~11.4): planner
"no valid path found" from (19.74, 2.37) (start inside inflation) -> clear costmap -> BackUp -> re-plan -> reached.
T1 output on the normal floor: delta_d max 0.006, > 0.005 for only 0.1 s (= practically no correction, as expected without slip).
radar/wheel 0.67 @<0.2, 0.92 @0.2-0.3, 0.97 @>0.3; slip (v>0.3) mean +0.051 p95 0.280; 26.3 V; AMCL end sd 0.14/0.05 m 3.0 deg.

## N41 — T1 run 2 (bag 20261215_194805_t1_run2; start along 0.75 sd 0.10/0.06 m 3.4 deg)
SUCCEEDED 80.9 s; driven 17.17 m (back 0.72); avg 0.187 m/s; 22.2 s at v>0.30. StopZone 1.3 s at along 6.88 side -0.38 (right box ~7.5).
2 back-ups (0.34 + 0.33 m) at along 11.6-11.8 side +0.2..+0.3: RPP "detected collision ahead" -> controller patience exceeded -> BackUp, twice
(board ~11.4 left). Area 10.3-11.8 = hardest part of the course (baseline 1 dithering, T1 1 no-valid-path, T1 2 two back-ups).
T1 delta_d max 0.004 (never > 0.005). radar/wheel 0.65 @<0.2, 0.86 @0.2-0.3, 0.96 @>0.3; slip mean +0.056 p95 0.266; 26.3 V.

## N42 — T1 run 3 (bag 20261215_195412_t1_run3; start along 0.70 sd 0.07/0.07 m 2.9 deg, after an extra /initialpose + wall turn)
SUCCEEDED 79.4 s; driven 17.20 m (back 0.70); avg 0.189 m/s; 24.4 s at v>0.30. StopZone 8.1 s at along 7.50 side -0.30 (right box ~7.5) -> BackUp 0.34;
2nd BackUp 0.35 m at along 10.78 side -0.05 (RPP controller patience exceeded). T1 delta_d max 0.016, > 0.005 for 0.3 s.
radar/wheel 0.69 @<0.2, 0.84 @0.2-0.3, 0.96 @>0.3; slip mean +0.069 p95 0.263; 26.3 V. Round 1 T1 1-3 DONE (61.8 / 80.9 / 79.4 s). Next IT2 1-3 (full restart arm:=it2).

## N43 — IT2 run 1 (bag 20261215_200058_it2_run1; full restart arm:=it2 + loc + nav + /initialpose; start sd 0.09/0.06 m 2.5 deg)
SUCCEEDED 58.0 s, NO reversing; stop 3.2 s at along 15.57 (0.3 m before goal; "Failed to make progress" once, then reached without back-up);
driven 15.97 m; avg 0.260 m/s; 29.4 s at v>0.30; collision monitor no change. radar/wheel 0.73/0.87/0.97; slip (v>0.3) mean +0.057 p95 0.272; 26.3 V.
IT2 delta_d = 0.000 in all 3510 msgs. Checked offline (slip + core erpm from the bag, same gate as the node: wheels >= 2.3 rad/s for >= 1 s AND
slip >= 0.05): 0 of 662 slip samples pass in IT2 run 1, 2 of 983 in T1 run 3 (slip 0.13 -> T1 max 0.016), 0 of 731 in baseline 3 -> zero output
is the 12-13 gate/deadband working as designed (big slip values only at low speed / speed-up = radar under-read). On the normal floor all arms
drive the same; a traction difference can only show where there is real slip.

## N44 — IT2 run 2 (bag 20261215_200615_it2_run2; start along 0.75 sd 0.14/0.09 m 3.8 deg)
SUCCEEDED 67.2 s; driven 16.67 m (back 0.35); avg 0.224 m/s; 21.7 s at v>0.30. Back-up 0.34 m at along 9.84 side -0.16 (RPP controller
patience exceeded, collision ahead, tight left section); StopZone 0.3+0.4 s right after. IT2 delta_d 0.000 (all). radar/wheel 0.73/0.87/0.96;
slip (v>0.3) mean +0.079 p95 0.285; 26.3 V; AMCL end sd 0.17/0.05 m 3.3 deg.

## N45 — IT2 run 3 (bag 20261215_201001_it2_run3; start along 0.80 sd 0.10/0.07 m 3.1 deg)
SUCCEEDED 55.5 s CLEAN (no stops, no reversing, only short SlowdownZones); avg 0.270 m/s; 24.9 s at v>0.30. IT2 delta_d max 0.002.
radar/wheel 0.73/0.86/0.97; slip (v>0.3) mean +0.067 p95 0.295; 26.3 V. ROUND 1 COMPLETE (B 79/73/52 s, T1 62/81/79 s, IT2 58/67/56 s).
User asked: make the TYRES slippery instead of the floor? (answered, nothing changed).

## N46 — SLIPPERY TYRES (user taped the wheels), IT2 Nav2 run with obstacles (bag 20261215_202457_it2_runtyre1, recording started/stopped by Claude)
Before: AMCL spread got loose after joystick moves (sd along 0.36 / side 0.14 m), user re-sent /initialpose (0.24/0.24 m 11 deg) and started without wall turn.
SUCCEEDED 59.1 s CLEAN (no stops, no reversing); avg 0.254 m/s; 23.4 s at v>0.30. radar/wheel 0.70 @<0.2, 0.87 @0.2-0.3, 0.97 @>0.3 (= normal tyres
0.96-0.98); slip (v>0.3) mean +0.073 p95 0.308 (normal tyres 0.05-0.09 / 0.25-0.32); IT2 delta_d 0.000; AMCL end sd 0.22/0.07 m 3.2 deg.
-> the tape made NO measurable extra slip at 0.4 m/s cruise.

## N47 — SLIPPERY TYRES run 2, IT2 (bag 20261215_203312_it2_runtyre2; tape ON confirmed by user; start after /initialpose, sd 0.26/0.27 m 11 deg)
SUCCEEDED 55.6 s, no reversing; StopZone 1.7 s at along 5.95 (box ~6.8 left); avg 0.271 m/s; 28.4 s at v>0.30. radar/wheel 0.77 / 0.96 / 0.98;
slip (v>0.3) mean +0.038 p95 0.233 (lower than normal tyres); IT2 delta_d max 0.002; AMCL end sd along 0.52 m (loose) / 0.08 m / 3.4 deg.
-> 2nd tape run again shows NO extra slip at cruise.

## N48 — 2026-12-15 ~20:40 TESTING FINISHED (user: "we dont need any more tests finished all testing over here")
Done: round 1 (baseline/T1/IT2 x3) + 2 IT2 taped-tyre runs, 11/11 goals. Round 2 (x2 per arm), person step-in test, EKF, AMCL beamskip replay,
slippery patch = NOT done (no more tests). Report: direction_test/experiments_1215/REPORT_experiments_2026-12-15.md + overview_all_runs.png.
