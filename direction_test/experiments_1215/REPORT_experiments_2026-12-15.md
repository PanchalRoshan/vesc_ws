# Experiment report – Nav2 + radar traction control, obstacle course
**Date:** Tue 15 Dec 2026, 19:15–20:35 · **Robot:** Sabby Robby (NUC, ROS 2 Jazzy) · **Status:** testing finished (user decision 15 Dec, 20:40)

## 1. What was tested
- **Task:** Nav2 drives from a fixed start mark (0.8 m from the lab end, corridor centre, facing down the corridor) to a fixed goal 16 m down the corridor, through an obstacle course (boxes and a board between ~6.5 m and ~15.5 m). The goal was sent by command (`/goal_pose` x 25.097, y 2.095), so it was identical in every run.
- **Arms (traction controllers):** baseline (no traction controller), T1 (type-1 fuzzy), IT2 (interval type-2 fuzzy). Plus 2 extra IT2 runs with **taped (slippery) tyres**.
- **Settings:** Nav2 settings frozen for all runs (commit 6486e47: max speed 0.4 m/s, bending stop zone, back-up 0.3 m, inflation cost_scaling_factor 5). FLC settings as of 12-13 (6228873: slip counts only when the wheels have been above 0.33 m/s for at least 1 s **and** slip ≥ 0.05).
- **Before each run:** AMCL spread checked (target ≤ ±0.10 m; starts were 0.07–0.15 m along, 0.05–0.09 m sideways, 2.5–3.8°). One exception: the two taped-tyre runs started right after `/initialpose` (±0.24 m, 11°).
- **Per arm switch:** full restart (bringup with `arm:=…`, localization, navigation, `/initialpose` at the mark).
- **Data:** one rosbag per run (`direction_test/tools/record_run.sh`): radar, slip, FLC output, motor duty, VESC state, odometry, Nav2 command chain, collision monitor, AMCL, plan, scans.
- **Analysis tool:** `direction_test/experiments_1215/run_ana.py` (same analysis for every bag).

## 2. Results per run
| Run | Result | Time [s] | Driven [m] | Back-ups | Stops ≥ 1 s | Time > 0.3 m/s [s] | Radar/wheel < 0.2 / 0.2–0.3 / > 0.3 m/s | Mean slip > 0.3 m/s (p95) | Max FLC correction (duty) |
|---|---|---|---|---|---|---|---|---|---|
| Baseline 1 | reached | 79.3 | 16.42 | 1 (at goal) | 0 | 22.1 | 0.75 / 0.93 / 0.97 | 0.093 (0.318) | – |
| Baseline 2 | reached | 72.6 | 16.21 | 1 | 1 (9.9 s, 6.1 m) | 24.3 | 0.71 / 0.89 / 0.97 | 0.062 (0.293) | – |
| Baseline 3 | reached | 51.8 | 15.44 | 0 | 0 | 28.3 | 0.73 / 0.85 / 0.98 | 0.048 (0.249) | – |
| T1 1 | reached | 61.8 | 16.07 | 1 | 0 | 27.3 | 0.67 / 0.92 / 0.97 | 0.051 (0.280) | 0.006 |
| T1 2 | reached | 80.9 | 17.17 | 2 | 1 (1.3 s, 6.9 m) | 22.2 | 0.65 / 0.86 / 0.96 | 0.056 (0.266) | 0.004 |
| T1 3 | reached | 79.4 | 17.20 | 2 | 1 (8.1 s, 7.5 m) | 24.4 | 0.69 / 0.84 / 0.96 | 0.069 (0.263) | 0.016 |
| IT2 1 | reached | 58.0 | 15.97 | 0 | 1 (3.2 s, before goal) | 29.4 | 0.73 / 0.87 / 0.97 | 0.057 (0.272) | 0.000 |
| IT2 2 | reached | 67.2 | 16.67 | 1 | 0 | 21.7 | 0.73 / 0.87 / 0.96 | 0.079 (0.285) | 0.000 |
| IT2 3 | reached | 55.5 | 15.55 | 0 | 0 | 24.9 | 0.73 / 0.86 / 0.97 | 0.067 (0.295) | 0.002 |
| IT2 + tape 1 | reached | 59.1 | 15.65 | 0 | 0 | 23.4 | 0.70 / 0.87 / 0.97 | 0.073 (0.308) | 0.000 |
| IT2 + tape 2 | reached | 55.6 | 15.92 | 0 | 1 (1.7 s, 6.0 m) | 28.4 | 0.77 / 0.96 / 0.98 | 0.038 (0.233) | 0.002 |

Battery: 26.3–26.4 V at the start and end of every run (min 26.1 V).

## 3. Summary per arm (mean of the runs)
| Arm | Runs | Goals reached | Mean time [s] | Back-ups (total) | Radar/wheel > 0.3 m/s | Mean slip > 0.3 m/s |
|---|---|---|---|---|---|---|
| Baseline | 3 | 3/3 | 67.9 | 2 | 0.973 | 0.068 |
| T1 | 3 | 3/3 | 74.0 | 5 | 0.963 | 0.059 |
| IT2 | 3 | 3/3 | 60.2 | 1 | 0.967 | 0.068 |
| IT2 + taped tyres | 2 | 2/2 | 57.4 | 0 | 0.975 | 0.056 |

![Paths and per-run results](overview_all_runs.png)

## 4. Findings
1. **Navigation:** all 11 runs reached the goal (11/11); no contact with obstacles was reported. Back-ups: 8 in total, each 0.33–0.36 m.
   - Most back-ups came from Nav2 squeezing through the tight left section at 9.8–11.8 m (left-wall box + board): "collision ahead" or "no valid path", then a back-up and re-plan.
   - Others: the box at 6.8 m / 7.5 m (stop zone), and once at the goal (arrival 16° off heading).
2. **Traction controllers on a normal floor:** T1 and IT2 made almost no corrections (max 0.016 duty, T1 run 3; IT2 0.000–0.002).
   - Checked offline: only 0–2 slip readings per run passed the 12-13 gate (wheels above 0.33 m/s for at least 1 s **and** slip ≥ 0.05). So the controllers correctly ignored the radar's low-speed under-reading and did not disturb normal driving.
3. **Radar vs wheels:** at > 0.3 m/s, radar ÷ wheel speed was 0.96–0.98 in every run. At lower speeds it reads low (0.65–0.77 below 0.2 m/s, 0.84–0.96 at 0.2–0.3 m/s), which is the known low-speed effect (12-12 / 12-15 sensor check).
4. **Time and back-up differences between arms come from Nav2's line through the course, not from the traction controller.** The controllers were practically inactive. With 3 runs per arm the differences (e.g. IT2 60 s vs T1 74 s) are run-to-run spread, not an effect of the controller. This should not be claimed as an IT2 benefit.
5. **Taped tyres did not create measurable slip:** radar/wheel 0.97–0.98 and mean slip 0.04–0.07, the same as normal tyres. At a steady 0.4 m/s the wheels need little force, so even taped tyres grip. The only visible effect was a looser AMCL along the corridor at the goal (±0.52 m in tape run 2).
6. **Localization:** the along-corridor AMCL spread grows to ±0.2–0.5 m over the 16 m drive; sideways stays ±0.04–0.08 m and heading ±2.6–3.6°. Facing the lab end wall before each run brings it back under ±0.10 m.

## 5. Deviations from the plan
- **Planned:** 5 runs per arm (2 rounds, battery-balanced). **Done:** round 1 only (3 per arm) + 2 taped-tyre IT2 runs. Round 2 (IT2 4–5, T1 4–5, baseline 4–5) was not run: the user finished testing on 15 Dec.
- Baseline 1: 2 recordings exist. `20261215_191506_baseline_run1` = standstill only (duplicate, ignore); `20261215_191551_baseline_run1` = the run.
- Baseline 2 started with an along spread of 0.15 m (no extra wall turn). The taped-tyre runs started straight after `/initialpose` (±0.24 m).
- No slippery floor patch was tested (parked by the user). So the traction benefit of T1/IT2 under real slip is **not** shown by these runs.

## 6. Data
- **Bags:** NUC and laptop `~/vesc_ws/direction_test/bags/20261215_19*_*`, `20261215_20*_*` (+ `_notes.txt` per run).
- **Plots:** `direction_test/experiments_1215/*_run*.png` (per run), `overview_all_runs.png`.
- **Tools:** `run_ana.py`, `overview_plot.py`.
- **Full log:** `RADAR_TRACTION_RECORD.md` N32–N47.
