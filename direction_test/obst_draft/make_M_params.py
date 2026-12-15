"""2026-12-13 SIM ONLY: left-wall stuck fixes, built from the robot file.
 M1: global costmap footprint_padding 0.05 (planner keeps 5 cm more room, e.g. for turn-on-the-spot places; controller stays 0.01)
 M2: behavior_server simulate_ahead_time 2.0 -> 3.0 (back-up looks 0.27 m behind instead of 0.18 m)
 M3: RPP use_velocity_scaled_lookahead_dist true (lookahead = speed x 1.5 s, 0.3..0.9 m: slower near turns -> spin starts where planned)
 M4: M1 + M2 + M3
 usage: make_M_params.py IN OUT M1|M2|M3|M4"""
import sys
IN, OUT, V = sys.argv[1:4]; s = open(IN).read()
def sub1(old, new, nth=1):
    global s
    assert s.count(old) >= nth, old
    i = -1
    for _ in range(nth): i = s.index(old, i + 1)
    s = s[:i] + new + s[i + len(old):]
fp = '      footprint: "[[0.162, 0.30], [0.162, -0.30], [-0.498, -0.30], [-0.498, 0.30]]"\n'
assert s.count(fp) == 2
if V in ('M1', 'M4'):
    sub1(fp, fp + '      footprint_padding: 0.05   # SIM M1 (global only)\n', nth=2)
if V in ('M2', 'M4'):
    sub1('    simulate_ahead_time: 2.0', '    simulate_ahead_time: 3.0   # SIM M2')
if V in ('M3', 'M4'):
    sub1('      use_velocity_scaled_lookahead_dist: false', '      use_velocity_scaled_lookahead_dist: true   # SIM M3')
open(OUT, 'w').write(s); print('wrote', OUT)
