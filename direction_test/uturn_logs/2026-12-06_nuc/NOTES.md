# U-turn and start tests, 2026-12-06 (NUC on the robot, laptop OFF the robot)

Setup: Intel NUC onboard (no 3 kg laptop near the axle any more), bringup `vesc_driver_node_phase2.launch.py gui:=false`,
`twist_to_duty` running, battery pack 26.5 V. Test script: `direction_test/uturn_ramp_test.py V W DEG ACC_W`
(Nav2-like ramp through the real twist_to_duty). Recordings (bags, not in git): `direction_test/bags/20261206_180926_uturn_nuc_left`
and `direction_test/bags/20261206_181937_uturn_nuc_right_straight`.

| Log | Command | Kick | Result (odom) | Start | Ear |
|---|---|---|---|---|---|
| `ramp_V0.18_W0.30_A0.15_181022` | left U-turn | 0.05 | 179 deg in 14.2 s, radius 0.84-0.85 m | >10 A for 0.5-0.6 s both motors | a little crrrk (casters turned by hand-pushing just before) |
| `ramp_V0.18_W0.30_A0.15_181308` | left U-turn | 0.05 | 178 deg in 14.3 s, radius 0.86-0.89 m | right wheel spins up at the kick (993 ERPM, slip burst 0.1 s) | a little less crrrk |
| `ramp_V0.18_W0.30_A0.15_181656` | left U-turn | 0.04 (live) | 179 deg in 15.0 s, radius 0.88-0.89 m | no spin (191 ERPM), >10 A 0.07 / 0.23 s | smoother |
| `ramp_V0.18_W-0.30_A0.15_181925` | right U-turn | 0.04 | 179 deg in 14.0 s, radius 0.74-0.75 m | >10 A 0.04 / 0.06 s (29 Nov: 0.06 / 0.10 s) | smooth |
| `ramp_V0.18_W0.30_A0.15_182150` | left U-turn | 0.04 | 179 deg in 14.9 s, radius 0.88-0.89 m | left < 10 A, right max 17.8 A | smooth |
| `ramp_V0.18_W-0.30_A0.15_182312` | right U-turn | 0.04 | 179 deg in 14.0 s, radius 0.73 m | left < 4 A | smooth |
| (no log, `kick_test.py linear 0.04 0.027` x2) | straight start, raw pedal | 0.04 held 1 s | 0.164 / 0.168 m/s after kick, cruise 0.095 / 0.091 m/s | rolling after 0.15 s; right wheel 933 ERPM (kick held 1 s) | crrrk |
| `ramp_V0.18_W0.05_A0.15_183029` | near-straight start (15 deg) | 0.05 | 10 deg in 3.5 s | kick 0.05 for 0.1 s, rolling at 0.1 s | a little smooth |
| `ramp_V0.18_W0.05_A0.15_183107` | near-straight start | 0.04 | INVALID: commands reached the motors only after 0.9 s (DDS discovery delay of the new script), then full-throttle jump | right wheel 657 ERPM | crrrk |
| `ramp_V0.18_W0.05_A0.15_183236` | near-straight start | 0.04 | 10 deg in 4.6 s | commands from t=0, even spin-up, no slip | smooth |

Reference (29 Nov, laptop on the robot, kick 0.05): left `../ramp_V0.18_W0.30_A0.15_184732` 179 deg in 13.9 s,
radius 0.82 m; right `../ramp_V0.18_W-0.30_A0.15_184829` 180 deg in 14.2 s, radius 0.75 m.

Conclusions:
- Without the laptop the turn radius is unchanged (left 0.85-0.89 m, right 0.73-0.75 m) -> Nav2 option A (planner radius 0.90 m) still fits.
- The start crrrk with kick 0.05 = the outer wheel spinning up (lighter robot, less grip). Kick 0.04: all U-turns and
  the clean straight start smooth -> `twist_to_duty.yaml` kick_duty 0.05 -> 0.04 (commit a5c376c).
- Test pitfalls: hand-pushing turns the casters (roll the robot forward ~30 cm before a test); a freshly started test
  script can take ~0.9 s to be heard by twist_to_duty; `kick_test.py` holds the kick 1 s (harsher than twist_to_duty,
  which stops the kick once /odom sees motion). The script's "no kick" print assumes a 0.05 kick.
