"""Make the U-turn settings from a nav2_params.yaml (2026-11-29 draft).  usage: make_uturn_params.py IN OUT
 1 planner: tightest curve 0.50 -> 0.80 m
 2 controller: curves tighter than 1.5 m radius are driven at 0.15 m/s (min speed 0.10 -> 0.15, scaling radius 0.9 -> 1.5)
 3 safety monitor: while TURNING (|w| >= 0.15 rad/s at v <= 0.16 m/s): stop zone 0.80 m, no slow-down;
   straight / normal driving keeps the old zones."""
import re, sys
s = open(sys.argv[1]).read()
def sub1(old, new):
    global s
    assert s.count(old) == 1, f'not found exactly once: {old!r}'
    s = s.replace(old, new)
sub1('      regulated_linear_scaling_min_radius: 0.9\n',
     '      regulated_linear_scaling_min_radius: 1.5   # 2026-11-29 (was 0.9): curves tighter than ~1.1 m run at the min speed below\n')
sub1('      regulated_linear_scaling_min_speed: 0.1\n',
     '      regulated_linear_scaling_min_speed: 0.15   # 2026-11-29 (was 0.1): U-turn at 0.15 m/s -> inner wheel 0.10 m/s, gets the kick (uturn_test 29 Nov)\n')
sub1('      minimum_turning_radius: 0.50       # [m] tightest curve (a U-turn needs ~1.9 m of width)\n',
     '      minimum_turning_radius: 0.80       # [m] 2026-11-29 (was 0.50): tightest curve the robot drives smoothly; a U-turn needs ~2.2 m of width\n')
TURN = {'SlowdownZone': ('[[-0.60, 0.02], [-0.60, -0.02], [-0.62, -0.02], [-0.62, 0.02]]', 'no slow-down while turning (halving put the inner wheel into the shaking range)'),
        'StopZone': ('[[0.80, 0.4], [0.80, -0.4], [0.17, -0.4], [0.17, 0.4]]', 'stop for anything within 0.80 m (incl. the camera blind zone, reported at ~0.75 m)')}
for zone, (pts, why) in TURN.items():
    i = s.index(f'    {zone}:'); j = s.index('      forward:\n', i)
    blk = s[i:j]
    assert blk.count('velocity_polygons: ["forward", "backward"]') == 1
    blk = blk.replace('velocity_polygons: ["forward", "backward"]', 'velocity_polygons: ["turn_left", "turn_right", "forward", "backward"]   # first match wins')
    add = ''
    for name, tmin, tmax in (('turn_left', 0.15, 2.0), ('turn_right', -2.0, -0.15)):
        add += (f'      {name}:                       # 2026-11-29: TURNING (|w| >= 0.15 rad/s at <= 0.16 m/s, e.g. a U-turn): {why}\n'
                f'        points: "{pts}"\n        linear_min: 0.0\n        linear_max: 0.16\n        theta_min: {tmin}\n        theta_max: {tmax}\n')
    s = s[:i] + blk + add + s[j:]
open(sys.argv[2], 'w').write(s); print('written', sys.argv[2])
