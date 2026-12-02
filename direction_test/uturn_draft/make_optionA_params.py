"""OPTION A (2026-11-29 draft, SIM ONLY): make U-turn settings from the robot's nav2_params.yaml.
usage: make_optionA_params.py IN OUT RADIUS MIN_SPEED [MIN_RADIUS ACC_W]     e.g. ... 0.90 0.18 1.5 0.15
 (optional, 29 Nov 18:35 ramp tests) MIN_RADIUS: curves tighter than this slow down to MIN_SPEED (was 0.9; 1.5 -> U-turn at 0.18);
 ACC_W: velocity smoother turn-rate ramp [rad/s^2] (was 0.50; 0.15 = smoothest start, uturn_ramp_test 0.18 0.30 180 0.15)
 1 planner: tightest curve 0.50 -> RADIUS (real tightest measured 29 Nov: 0.81 m at v 0.18 / w 0.30)
 2 controller: curves never slower than MIN_SPEED (was 0.10) -> inner wheel >= MIN_SPEED - 0.267*0.30
 3 safety monitor: while TURNING (|w| >= 0.15 rad/s, v <= 0.21 m/s): stop zone 0.80 m, no slow-down
   (halving v and w put the inner wheel into the shaking range, run9); straight driving keeps the old zones."""
import sys
s = open(sys.argv[1]).read(); RADIUS, MINV = float(sys.argv[3]), float(sys.argv[4])
MINR, ACCW = (float(sys.argv[5]), float(sys.argv[6])) if len(sys.argv) == 7 else (None, None)
def sub1(old, new):
    global s
    assert s.count(old) == 1, f'not found exactly once: {old!r}'
    s = s.replace(old, new)
sub1('      regulated_linear_scaling_min_speed: 0.1\n',
     f'      regulated_linear_scaling_min_speed: {MINV}   # 2026-11-29 (was 0.1): inner wheel >= {MINV} - 0.267*0.30 = {MINV - 0.0801:.3f} m/s in curves\n')
sub1('      minimum_turning_radius: 0.50       # [m] tightest curve (a U-turn needs ~1.9 m of width)\n',
     f'      minimum_turning_radius: {RADIUS}       # [m] 2026-11-29 (was 0.50): REAL tightest curve is 0.81 m (uturn_test 0.6/0.18)\n')
if MINR is not None:
    sub1('      regulated_linear_scaling_min_radius: 0.9\n',
         f'      regulated_linear_scaling_min_radius: {MINR}   # 2026-11-29 (was 0.9): curves tighter than ~{MINR * MINV / 0.2:.2f} m run at the min speed {MINV}\n')
    sub1('    max_accel: [0.30, 0.0, 0.50]\n',
         f'    max_accel: [0.30, 0.0, {ACCW}]   # 2026-11-29 (turn ramp was 0.50): turn builds up slowly -> both wheels start together (uturn_ramp_test)\n')
TURN = {'SlowdownZone': ('[[-0.60, 0.02], [-0.60, -0.02], [-0.62, -0.02], [-0.62, 0.02]]', 'no slow-down while turning (halving put the inner wheel into the shaking range)'),
        'StopZone': ('[[0.80, 0.4], [0.80, -0.4], [0.17, -0.4], [0.17, 0.4]]', 'stop for anything within 0.80 m (incl. the camera blind zone, reported at ~0.75 m)')}
for zone, (pts, why) in TURN.items():
    i = s.index(f'    {zone}:'); j = s.index('      forward:\n', i)
    blk = s[i:j]
    assert blk.count('velocity_polygons: ["forward", "backward"]') == 1
    blk = blk.replace('velocity_polygons: ["forward", "backward"]', 'velocity_polygons: ["turn_left", "turn_right", "forward", "backward"]   # first match wins')
    add = ''
    for name, tmin, tmax in (('turn_left', 0.15, 2.0), ('turn_right', -2.0, -0.15)):
        add += (f'      {name}:                       # 2026-11-29: TURNING (|w| >= 0.15 rad/s at <= 0.21 m/s, e.g. a U-turn): {why}\n'
                f'        points: "{pts}"\n        linear_min: 0.0\n        linear_max: 0.21\n        theta_min: {tmin}\n        theta_max: {tmax}\n')
    s = s[:i] + blk + add + s[j:]
open(sys.argv[2], 'w').write(s); print('written', sys.argv[2])
