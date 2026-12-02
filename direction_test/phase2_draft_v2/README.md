# Phase-2 drafts, version 2 (rebuilt 2026-11-24 on today's code)

Nothing here is applied. Each item needs your review and yes; it is then copied into `src/`,
backed up first, and built with a plain `colcon build`.

`orig/` = copies of the **current** source files (24 Nov), so every `*.diff` shows exactly what
would change in your code today. The first drafts (19 Nov) are kept in `../phase2_draft/` for reference;
do **not** apply those: they would undo D2 (wheel radii) and the scan fixes (B/C).

| Draft | What it changes | Needed for | Status vs 19 Nov |
|---|---|---|---|
| `t1_flc_node.py` (`t1_flc_node.diff`) | **Safety fix:** when the duty commands stop, send one stop, then go quiet (old code kept repeating the last duty). Adds `reduction_mode` absolute/proportional + `d_ref`. | T1 arm | same change as 19 Nov |
| `it2_flc_node.py` (`it2_flc_node.diff`) | Same stale-command stop + `reduction_mode` / `d_ref`. | IT2 arm | same change as 19 Nov |
| `slip_estimator.py` (`slip_estimator.diff`) | Thesis features missing in the code: windowed **median** (spike filter), **radar-lost gate**, RANSAC speed fit, `wheel_speed_scale`, `/radar/twist` for an EKF. | all arms | **2 updates:** notes now say `/odom` uses the tape-calibrated radii (keep `wheel_speed_scale` 1.0); **`gate_wheel_min` 0.15 → 0.05** (0.15 was above the Nav2 speed 0.10 m/s, so a radar drop-out would have looked like 100 % slip and the FLC would cut the motors) |
| `vesc_driver_node_phase2.launch.py` (`vesc_driver_node_phase2_vs_edit.diff`) | New bringup = today's `vesc_driver_node_edit.launch.py` **plus** radar (SICK RMS2000), slip estimator and the `arm:=baseline / t1 / it2` switch, `flc_dry_run:=true` (watch only), optional `use_ekf`. | phase 2 | **rebuilt:** now has today's scan setup (`/scan_raw`, 60 rows, `scan_edge_filter` → `/scan`) |
| `odometry/` (`odometry_publish_tf.diff`) | `publish_tf` switch (off only when an EKF owns odom → base_footprint). | EKF only | **rebuilt** on top of D2 (radii 0.13853 / 0.14848 kept) |
| `ekf_phase2.yaml` | EKF settings (wheel + radar + camera IMU). | EKF only | unchanged; **EKF dropped from the plan** (24 Nov) |

## Order (from PLAN_NOV.md)
1. **Radar online + radar check first** (listening only). Key question: does the radar measure
   speeds as low as **0.10 m/s** (the Nav2 speed)? The thesis only tested 1.1 m/s. If it reads ~0 at
   0.10 m/s, the controller can't work at Nav2 speed and the phase-2 speed must go up.
2. Review + apply: `t1_flc_node`, `it2_flc_node`, `slip_estimator`, `vesc_driver_node_phase2.launch.py`
   (+ `setup.py`/`package.xml` entries if needed, checked at apply time).
3. Safe tests: `flc_dry_run:=true` with Nav2 → wheels lifted → floor → slippery patch.

Odometry `publish_tf` and the EKF are only needed if the EKF comes back.
