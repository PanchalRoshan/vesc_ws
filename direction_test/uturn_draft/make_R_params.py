"""SIM ONLY (2026-12-12, after VESC encoder setup): from the robot's nav2_params.yaml (0.4 m/s + map walls in local costmap).
 R0: robot file as is.   R1: R0 + turn on the spot: planner SmacPlanner2D (path may start in any direction),
 RPP use_rotate_to_heading true at 0.4 rad/s (spin04 tested smooth on the floor), smoother angular limit 0.3 -> 0.4.
 usage: make_R_params.py IN OUT [R1]"""
import sys
s = open(sys.argv[1]).read()
def sub1(old, new):
    global s
    assert s.count(old) == 1, f'not found exactly once: {old!r}'
    s = s.replace(old, new)
V = sys.argv[3] if len(sys.argv) > 3 else 'R0'
if V in ('R2', 'R3', 'R4', 'R5', 'R6'):   # R6 = R5 + RPP max_angular_accel 3.2 (Nav2 default; 0.5 stalls the spin start at 0.025 rad/s)   # R5 = R4 + collision monitor: no slow-down while standing/spinning on the spot   # R4 = R3 + progress checker that counts turning on the spot as progress   # R2 = R1 cleaned (spin speed set on the existing line) + arrive facing the goal (spin at the end); R3 = R2 with Lattice planner
    sub1('      rotate_to_heading_angular_vel: 0.3', '      rotate_to_heading_angular_vel: 0.4   # SIM R2/R3')
    sub1('      use_rotate_to_heading: false ', '      use_rotate_to_heading: true  # SIM R2/R3 ')
    sub1('      yaw_goal_tolerance: 6.28 ', '      yaw_goal_tolerance: 0.25   # SIM R2/R3 ')
    sub1('    max_velocity: [0.40, 0.0, 0.30]', '    max_velocity: [0.40, 0.0, 0.40]   # SIM R2/R3')
    sub1('    min_velocity: [-0.10, 0.0, -0.30]', '    min_velocity: [-0.10, 0.0, -0.40]   # SIM R2/R3')
    if V == 'R2':
        sub1('      plugin: "nav2_smac_planner::SmacPlannerHybrid"\n', '      plugin: "nav2_smac_planner::SmacPlanner2D"   # SIM R2\n      cost_travel_multiplier: 2.0   # SIM R2\n')
    else:
        if V == 'R6':
            sub1('      max_angular_accel: 0.5\n', '      max_angular_accel: 3.2   # SIM R6\n')
        if V in ('R5', 'R6'):
            sub1('      velocity_polygons: ["turn_left", "turn_right", "forward", "backward"]   # first match wins\n      turn_left:                       # 2026-11-29: TURNING (|w| >= 0.15 rad/s at <= 0.21 m/s, e.g. a U-turn): no slow-down',
                 '      velocity_polygons: ["spin", "turn_left", "turn_right", "forward", "backward"]   # SIM R5\n'
                 '      spin:   # SIM R5: standing / turning on the spot (|v| <= 0.02): no slow-down (halving stalled the RPP spin ramp at 0.025 rad/s)\n'
                 '        points: "[[-0.60, 0.02], [-0.60, -0.02], [-0.62, -0.02], [-0.62, 0.02]]"\n'
                 '        linear_min: -0.02\n        linear_max: 0.02\n        theta_min: -2.0\n        theta_max: 2.0\n'
                 '      turn_left:                       # 2026-11-29: TURNING (|w| >= 0.15 rad/s at <= 0.21 m/s, e.g. a U-turn): no slow-down')
        if V in ('R4', 'R5', 'R6'):
            sub1('      plugin: "nav2_controller::SimpleProgressChecker"\n', '      plugin: "nav2_controller::PoseProgressChecker"   # SIM R4\n      required_movement_angle: 0.5   # SIM R4\n')
        sub1('      plugin: "nav2_smac_planner::SmacPlannerHybrid"\n', '      plugin: "nav2_smac_planner::SmacPlannerLattice"   # SIM R3\n'
             '      lattice_filepath: "/opt/ros/jazzy/share/nav2_smac_planner/sample_primitives/5cm_resolution/1m_turning_radius/diff/output.json"   # SIM R3\n'
             '      allow_reverse_expansion: false   # SIM R3\n')
if V == 'R1':
    sub1('      plugin: "nav2_smac_planner::SmacPlannerHybrid"\n', '      plugin: "nav2_smac_planner::SmacPlanner2D"   # SIM R1\n      cost_travel_multiplier: 2.0   # SIM R1\n')
    sub1('      use_rotate_to_heading: false ', '      rotate_to_heading_angular_vel: 0.4   # SIM R1\n      use_rotate_to_heading: true  # SIM R1 ')
    sub1('    max_velocity: [0.40, 0.0, 0.30]', '    max_velocity: [0.40, 0.0, 0.40]   # SIM R1')
    sub1('    min_velocity: [-0.10, 0.0, -0.30]', '    min_velocity: [-0.10, 0.0, -0.40]   # SIM R1')
open(sys.argv[2], 'w').write(s); print('wrote', sys.argv[2])
