"""SIM ONLY (2026-12-12, after the wall hit 13:07): variants from the robot's nav2_params.yaml (has B, C, straight-path fix).
usage: make_E_params.py IN OUT A|AD  [REVERSE_SPEED]
 A : local costmap gets the saved-map walls (static_layer /clean_map) -> BackUp collision check sees walls behind;
     behavior_server simulate_ahead_time 2.0 -> 4.0 (looks 0.36 m ahead at 0.09 m/s instead of 0.18 m)
 AD: A + planner may reverse (REEDS_SHEPP, reverse_penalty 2.0, RPP allow_reversing) + smoother min_velocity x = -REVERSE_SPEED"""
import sys
s = open(sys.argv[1]).read(); MODE = sys.argv[3]
def sub1(old, new):
    global s
    assert s.count(old) == 1, f'not found exactly once: {old!r}'
    s = s.replace(old, new)
sub1('      plugins: ["obstacle_layer", "inflation_layer"]\n',
     '      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]   # SIM E 2026-12-12: map walls too\n'
     '      static_layer:\n        plugin: "nav2_costmap_2d::StaticLayer"\n        map_topic: /clean_map\n        map_subscribe_transient_local: True\n')
sub1('    simulate_ahead_time: 2.0\n', '    simulate_ahead_time: 4.0   # SIM E 2026-12-12\n')
if MODE == 'AD':
    sub1('      motion_model_for_search: "DUBIN"   # forward driving only, no reversing\n',
         '      motion_model_for_search: "REEDS_SHEPP"   # SIM E 2026-12-12\n      reverse_penalty: 2.0\n')
    sub1('      allow_reversing: false\n', '      allow_reversing: true   # SIM E\n')
    sub1('    min_velocity: [-0.10, 0.0, -0.30]', f'    min_velocity: [-{float(sys.argv[4]):.2f}, 0.0, -0.30]   # SIM E')
open(sys.argv[2], 'w').write(s); print('wrote', sys.argv[2])
