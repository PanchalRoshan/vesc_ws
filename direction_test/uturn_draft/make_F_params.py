"""SIM ONLY (2026-12-12): from sim_EAD18.yaml (A + reversing planner at 0.18).  usage: make_F_params.py IN OUT [fast]
 F1: robot must ARRIVE facing the goal direction (yaw_goal_tolerance 6.28 -> 0.5 rad = 29 deg; EAD18 arrived backwards in U1)
     + reverse_penalty 2.0 -> 5.0 (EAD18 reversed 23-26 s straight back to the goal in U1/U2)
 fast: + speed 0.4 straight (desired_linear_vel 0.4, smoother max 0.40) and regulated_linear_scaling_min_radius 1.5 -> 3.0 (curves stay 0.18)"""
import sys
s = open(sys.argv[1]).read()
def sub1(old, new):
    global s
    assert s.count(old) == 1, f'not found exactly once: {old!r}'
    s = s.replace(old, new)
sub1('      yaw_goal_tolerance: 6.28', '      yaw_goal_tolerance: 0.5   # SIM F')
sub1('      reverse_penalty: 2.0\n', '      reverse_penalty: 5.0   # SIM F\n')
if len(sys.argv) > 3 and sys.argv[3] == 'fast':
    sub1('      desired_linear_vel: 0.2 ', '      desired_linear_vel: 0.4 ')
    sub1('      regulated_linear_scaling_min_radius: 1.5 ', '      regulated_linear_scaling_min_radius: 3.0 ')
    sub1('    max_velocity: [0.20, 0.0, 0.30]', '    max_velocity: [0.40, 0.0, 0.30]')
open(sys.argv[2], 'w').write(s); print('wrote', sys.argv[2])
