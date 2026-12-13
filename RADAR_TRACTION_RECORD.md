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
