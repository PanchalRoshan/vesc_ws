"""SIM ONLY (2026-12-11): reversing planner variants made from the robot's nav2_params.yaml (which has B+C).
usage: make_D_params.py IN OUT MIN_REVERSE_SPEED     e.g. ... -0.10  (keep)  or  -0.20 (reverse as fast as forward)
 D: Smac Hybrid motion model DUBIN (forward only) -> REEDS_SHEPP (forward + reverse, reverse_penalty 2.0 = Nav2 default)
    RPP allow_reversing false -> true (follows the reverse parts of the path)
    velocity_smoother min_velocity x = MIN_REVERSE_SPEED (RPP reverses at desired_linear_vel 0.2; a lower cap shrinks
    only v, not w -> tighter real curves than planned)."""
import sys
s = open(sys.argv[1]).read()
def sub1(old, new):
    global s
    assert s.count(old) == 1, f'not found exactly once: {old!r}'
    s = s.replace(old, new)
sub1('      motion_model_for_search: "DUBIN"   # forward driving only, no reversing\n',
     '      motion_model_for_search: "REEDS_SHEPP"   # SIM D 2026-12-11: forward AND reverse\n      reverse_penalty: 2.0               # Nav2 default, written out\n')
sub1('      allow_reversing: false\n', '      allow_reversing: true            # SIM D 2026-12-11\n')
sub1('    min_velocity: [-0.10, 0.0, -0.30]', f'    min_velocity: [{float(sys.argv[3]):.2f}, 0.0, -0.30]   # SIM D 2026-12-11')
open(sys.argv[2], 'w').write(s); print('wrote', sys.argv[2])
