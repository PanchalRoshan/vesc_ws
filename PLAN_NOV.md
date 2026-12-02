# Sabby Robby: plan to 30 November 2026
Tick a box by changing `[ ]` to `[x]`. About 3 h per day.
*Updated Mon 24 Nov (evening): phase 1 almost done; phase 2 ahead of the squeezed plan; **T1 skipped (baseline vs IT2 only)**; EKF dropped.*

## Every session (5 min)
- [ ] Batteries charged (about 13.3 V or more each; charger: LiFePO4 mode, EIN on, FEHLER off)
- [ ] VESC USB: **right** wheel's first, then the left (`ls /dev/ttyACM*` shows two)
- [ ] `ls /dev/input/js*` shows **one** device (if two: `sudo systemctl restart bluetooth`)
- [ ] Joystick deadman = **left top button (LB)**
- [ ] E-stop in reach, corridor clear of overhangs and low objects

## Start-up order
**Phase 1 (camera + Nav2):**
1. `ros2 launch ros2_vesc_drv vesc_driver_node_edit.launch.py` (batteries ON first), wait ~15 s
2. `ros2 launch sabby_nav localization.launch.py mode:=amcl`
3. RViz: TopDownOrtho, zoom in, **2D Pose Estimate** with a long arrow along the walls
4. `ros2 launch sabby_nav navigation.launch.py` → "Managed nodes are active" (start kick is on by default)
5. **2D Goal Pose**, arrow dragged **along the corridor**

**Phase 2 (same, plus radar + slip check + traction controller):** replace step 1 with
`ros2 launch ros2_vesc_drv vesc_driver_node_phase2.launch.py arm:=baseline` (controller off) or `arm:=it2` (controller on);
add `flc_dry_run:=true` to let the controller only watch. Radar on its own: `ros2 run sick_scan_xd sick_generic_caller ~/vesc_ws/install/ros2_vesc_drv/share/ros2_vesc_drv/config/custom_radar.launch`

---

## Phase 1: Nav2 with the camera

### Day 1 · Wed 19 Nov (done 21 Nov)
- [x] RViz: type each topic + **Enter**; `/clean_map` → Transient Local; the two costmaps → costmap colour; **Ctrl+S** (saved 24 Nov: all topics, LaserScan `/scan`, TopDownOrtho view)
- [x] Camera test: `/scan` steady (7.6 Hz after the spatial filter was switched off)
- [x] Box 1 m in front → scan says 1.007 m
- ✅ Done

### Day 2 · Thu 20 Nov: localization (done 22 Nov, via the fallback)
- [x] ~~RTAB-Map localization~~: did not localize
- [x] **Fallback decided: AMCL mode** (`mode:=amcl` + 2D Pose Estimate)
- [x] Scan dots sit on the clean map's walls; driving: AMCL within 5–12 cm sideways
- [x] Extra fixes: wheel radii (D2), scan slice 60 rows + edge filter (B/C), AMCL reads the uncut scan (F), `speed_per_duty` 6.50 (E)
- ✅ Done

### Day 3 · Fri 21 Nov: first Nav2 drives (done 22 Nov)
- [x] `ros2 launch sabby_nav navigation.launch.py`
- [x] Kick 0.05 → **permanent** in the yaml (24 Nov)
- [x] Goal ahead (9.6 m goal reached, 0.14 m off) + **U-turn while rolling**
- [x] Loops before the goal → fix **G** (replan only if blocked), sim-tested 60 runs, applied 24 Nov
- [ ] **Real drive with G:** goal ~5 m ahead, plan line stays the same, no loop at the end
- [ ] Goal ahead **and to the side** (~0.5 m off the centre)
- ✅ **PHASE 1 DONE** when both boxes above are ticked

---

## Phase 2: radar traction control under Nav2 — **baseline vs IT2** (T1 skipped 24 Nov)

### Mon 24 Nov: radar online + phase-2 code (done, ahead of plan)
- [x] Ethernet 192.168.0.100 ↔ radar 192.168.0.1, radar data 10 frames/s
- [x] Radar TF fix (`tf_publish_rate` 0, permanent)
- [x] Standstill radar tests: noise ±0.004 m/s, steps 0.01 m/s, position matches the camera, tilt 25° = model, VESC voltage = multimeter (26.60 vs 26.53 V)
- [x] Phase-2 code reviewed (A IT2 + T1 safety fix, B slip check, C phase-2 start file) → applied + built (backups `direction_test/backup_2026-11-24/phase2/`)
- [x] Logic test (pretend data): pass-through, eases off with slip, **one stop then silence when commands stop**, watch-only sends nothing; slip check ignores spikes and radar drop-outs
- [x] Start-up test on the robot (VESC USB unplugged, `arm:=it2`): everything runs, joystick command passes through the controller
- [x] Recording kit for Saturday: `direction_test/tools/record_run.sh ARM RUN "note"` (Ctrl+C to stop), about 9 MB per minute
- [x] **Wheels-lifted test** (moved forward from Wed; bags `lifted_run1–3`): both wheels and directions correct, wheels stop when LB is released, radar-hiccup guard stays calm; with the guard off the controller eases off on full slip — thesis mode 0.050 → 0.017 with a little pulsing, **gentle mode 0.050 → 0.039, smooth (3–4× less wobble) → gentle mode looks better at Nav2 speed**
- [ ] G test + side goal (phase 1, above)

### Tue 25 Nov: moving radar test (listening only)
- [ ] Slip check running; drive straight at **0.10** m/s (Nav2 or ~60 % stick) and ~0.23 m/s (full stick), plus a curve
- [ ] Radar speed = wheel speed on a normal floor (slip ≈ 0)? `wheel_speed_scale` stays 1.0?
- [ ] Decide: "standing still" threshold `vego_min` 0.05 → 0.02 (so slips above 50 % at 0.10 m/s are seen), radar-lost guard on/off, spike filter 5 or 3 frames
- [ ] Decide the phase-2 Nav2 speed and the correction mode (thesis `absolute` or gentle `proportional`; the lifted test favours gentle)
- ✅ Done when the radar speed matches reality

### Wed 26 Nov: remaining safe tests
- [ ] Watch-only with Nav2 (`arm:=it2 flc_dry_run:=true`): ease-off ≈ 0 on a normal floor
- [x] ~~Wheels lifted~~ (done Mon 24, see above)
- [ ] Get the slippery-patch material + tape marks ready
- ✅ Done when the controller is proven safe on the real motors

### Thu 27 Nov: Nav2 + controller on a normal floor
- [ ] Nav2 goals with `arm:=it2` behave like `arm:=baseline`
- [ ] Lay out the slippery patch (about 2 m)
- ✅ Done when nothing changes on a normal floor

### Fri 28 Nov: slippery patch
- [ ] Nav2 route across the patch: a few quick runs, baseline vs IT2
- [ ] Tune `dd_max` / `d_ref` / kick if it stalls or stutters
- [ ] **Freeze all settings at the end of the day**
- ✅ Done when the controller visibly reduces slip

### Sat 29 Nov: comparison runs
- [ ] Baseline × 5
- [ ] IT2 × 5 (runs mixed in order; more if time allows)
- [ ] Every run: battery voltage (logged from the VESCs), rosbag, tape-measured end position
- [ ] Re-wet the patch between runs
- ✅ Done when all runs are recorded

### Sun 30 Nov: analysis + buffer
- [ ] Per arm: sideways end error, total end error, peak slip, recovery time
- [ ] Back up rosbags and code (git commit, with your OK)
- ✅ **FINISHED**

---

## Already cut
- ~~EKF day~~ (24 Nov): AMCL + the corrected odometry already work
- ~~Re-mapping~~: AMCL on the existing clean map
- ~~T1 runs~~ (24 Nov): only baseline vs IT2 (T1 keeps its safety fix)

## If behind schedule again, cut next
1. Fewer speeds in the radar test (0.10 m/s only)
2. Fewer comparison runs (minimum 3 per arm)

**Never cut:** the stop-on-stale-command safety fix and the staged safety tests (watch-only → wheels lifted → floor → patch).
