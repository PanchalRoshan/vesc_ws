"""SIM ONLY (2026-12-13): obstacle passing variants from the robot's nav2_params.yaml (= R6 after the spin fix).
 K1: global costmap updates 5x/s (was 1) + StopZone 'spin' case (no stop while turning ON THE SPOT, |v| <= 0.02: the front corners
     only sweep 0.34 m from the axle, the camera sees nothing closer than ~0.75 m anyway) - use with bt_K1.xml
 K2: StopZone 'spin' case + Lattice rotation_penalty 5 -> 1 (plans may turn on the spot to get round something close)
     + RPP rotate_to_heading_min_angle 0.785 -> 0.5 (turn on the spot first if the path bends > 29 deg); ORIGINAL BT, global costmap 1 Hz
 K4: K2 + StopZone 5 cm beside the body (was 10 cm: +-0.40 -> +-0.35) for passing close by
 K5: K4 + SlowdownZone forward +-0.5 -> +-0.65 (half speed while passing anything within 0.35 m beside the body)
 K6: robot file + behavior_server 'drive_on_heading' plugin (for bt_K6.xml forward escape)
 usage: make_K_params.py IN OUT K1|K2|K4|K5|K6"""
import sys
s = open(sys.argv[1]).read(); V = sys.argv[3]
def sub1(old, new):
    global s
    assert s.count(old) == 1, f'not found exactly once: {old!r}'
    s = s.replace(old, new)
if V == 'K6':
    sub1('    behavior_plugins: ["spin", "backup", "wait"]\n', '    behavior_plugins: ["spin", "backup", "wait", "drive_on_heading"]   # SIM K6\n    drive_on_heading:   # SIM K6\n      plugin: "nav2_behaviors::DriveOnHeading"   # SIM K6\n')
if V in ('K2', 'K4', 'K5'):
    sub1('      allow_reverse_expansion: false', '      rotation_penalty: 1.0   # SIM K2\n      allow_reverse_expansion: false')
    sub1('      rotate_to_heading_min_angle: 0.785\n', '      rotate_to_heading_min_angle: 0.5   # SIM K2\n')
if V == 'K1':
    sub1('      update_frequency: 1.0\n', '      update_frequency: 5.0   # SIM K1\n')
if V == 'K5':
    sub1('"[[1.5, 0.5], [1.5, -0.5], [0.17, -0.5], [0.17, 0.5]]"', '"[[1.5, 0.65], [1.5, -0.65], [0.17, -0.65], [0.17, 0.65]]"   # SIM K5')
if V in ('K4', 'K5'):
    for a, b in (('"[[0.80, 0.4], [0.80, -0.4], [0.17, -0.4], [0.17, 0.4]]"', '"[[0.80, 0.35], [0.80, -0.35], [0.17, -0.35], [0.17, 0.35]]"   # SIM K4'),
                 ('"[[0.95, 0.4], [0.95, -0.4], [0.17, -0.4], [0.17, 0.4]]"', '"[[0.95, 0.35], [0.95, -0.35], [0.17, -0.35], [0.17, 0.35]]"   # SIM K4')):
        assert s.count(a) >= 1, a; s = s.replace(a, b)
if V in ('K1', 'K2', 'K4', 'K5'):
    sub1('''      velocity_polygons: ["turn_left", "turn_right", "forward", "backward"]   # first match wins
      turn_left:                       # 2026-11-29: TURNING (|w| >= 0.15 rad/s at <= 0.21 m/s, e.g. a U-turn): stop for anything''',
         '''      velocity_polygons: ["spin", "turn_left", "turn_right", "forward", "backward"]   # SIM K1
      spin:   # SIM K1
        points: "[[-0.60, 0.02], [-0.60, -0.02], [-0.62, -0.02], [-0.62, 0.02]]"
        linear_min: -0.02
        linear_max: 0.02
        theta_min: -2.0
        theta_max: 2.0
      turn_left:                       # 2026-11-29: TURNING (|w| >= 0.15 rad/s at <= 0.21 m/s, e.g. a U-turn): stop for anything''')
open(sys.argv[2], 'w').write(s); print('wrote', sys.argv[2])
