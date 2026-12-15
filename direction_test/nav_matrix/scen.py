"""2026-12-13 navigation test matrix (SIM ONLY). Positions in corridor coordinates: along (m from the lab-end point END=(9.21,0.20)),
side (+ = left, walls at +-1.5), heading (deg vs corridor, 0 = toward the glass doors at along ~24.1).
Obstacles: OBST = 'along,side,size,appear_at_robot_along;...' (square boxes; appear 0 = there from the start).
usage: scen.py list | scen.py env NAME"""
import math, sys
U = 0.1187; EX, EY = 9.21, 0.20
import os
if os.environ.get('MAPSTRAIGHT') == '1': U, EY = 0.0, 0.0   # 2026-12-14 straightened map copy: x = 9.21 + along, y = side
def P(a, s, h):
    return EX + a * math.cos(U) - s * math.sin(U), EY + a * math.sin(U) + s * math.cos(U), U + math.radians(h)
S = {}
def add(name, start, goal, obst='', tmo=200): S[name] = (start, goal, obst, tmo)
# --- U-turns from everywhere (goal 5 m behind) ---
add('U01_mid',            (12, 0.0, 0),   (7, 0.0, 180))
add('U02_right05',        (12, -0.5, 0),  (7, -0.5, 180))
add('U03_right09',        (12, -0.9, 0),  (7, 0.0, 180))
add('U04_left05',         (12, 0.5, 0),   (7, 0.5, 180))
add('U05_left09',         (12, 0.9, 0),   (7, 0.0, 180))
add('U06_left10_real1333',(10.30, 0.97, 2), (1.70, 0.54, 180))
add('U07_left09_facewall',(12, 0.9, 15),  (7, 0.0, 180))
add('U08_right09_facewall',(12, -0.9, -15), (7, 0.0, 180))
add('U09_glassdoors',     (21.5, 0.0, 0), (16, 0.0, 180))
add('U10_glass_close',    (22.8, 0.0, 0), (17, 0.0, 180))
add('U11_labend',         (2.0, 0.0, 180), (7, 0.0, 0))
add('U12_left12_tight',   (12, 1.1, 0),   (7, 0.0, 180))
add('U13_right12_tight',  (12, -1.1, 0),  (7, 0.0, 180))
add('U14_short_2m',       (12, 0.0, 0),   (10, 0.0, 180))
add('U15_goal_side_behind',(12, 0.8, 0),  (8, -0.8, 180))
# --- curves / side goals / turns ---
add('C01_lane_change',    (5, 0.0, 0),    (9, 0.9, 0))
add('C02_diagonal',       (6, -0.9, 0),   (12, 0.9, 0))
add('C03_turn90_inplace', (10, 0.0, 0),   (10.1, 0.0, 90))
add('C04_goal_beside',    (10, -0.6, 0),  (10.5, 0.7, 0))
add('C05_start_crooked',  (5, 0.0, 40),   (11, 0.0, 0))
add('C06_long',           (1.9, 0.0, 0),  (21.4, 0.0, 0), tmo=150)
add('C07_reverse_long',   (21.4, 0.0, 180), (1.9, 0.0, 180), tmo=150)
# --- obstacles (route along 5 -> 15 in the middle unless said) ---
add('O01_box_centre',     (5, 0.0, 0), (15, 0.0, 0), '10,0.0,0.5,0')
add('O02_slalom',         (5, 0.0, 0), (15, 0.0, 0), '8,0.4,0.5,0;10.5,-0.4,0.5,0')
add('O03_gap110',         (5, 0.0, 0), (15, 0.0, 0), '10,-0.80,0.5,0;10,0.80,0.5,0')
add('O04_person_steps_in',(5, 0.0, 0), (15, 0.0, 0), '9,0.0,0.4,7.94')
add('O05_person_0.8m',    (5, 0.0, 0), (15, 0.0, 0), '9,0.0,0.4,8.2')
add('O06_box_left_wall',  (5, 0.6, 0), (15, 0.6, 0), '10,1.0,0.5,0')
add('O07_two_staggered',  (5, 0.0, 0), (15, 0.0, 0), '10,0.3,0.5,0;11.2,-0.4,0.5,0')
add('O08_box_after_uturn',(12, 0.0, 0), (5, 0.0, 180), '8.5,0.0,0.5,0')
add('O09_chair_right',    (5, 0.0, 0), (15, 0.0, 0), '10,-0.45,0.5,0')
add('O10_two_people_line',(5, 0.0, 0), (15, 0.0, 0), '9,0.25,0.4,0;9.6,-0.35,0.4,0')
add('O11_box_at_goal',    (5, 0.0, 0), (12, 0.0, 0), '12.6,0.0,0.5,0')
add('O12_blocked_fully',  (5, 0.0, 0), (15, 0.0, 0), '10,-1.0,0.6,0;10,0.0,0.6,0;10,1.0,0.6,0', tmo=90)
add('Z1_zigzag15',        (5, 0.0, 0), (15, 0.0, 0), '8,0.4,0.5,0;9.5,-0.4,0.5,0;11,0.4,0.5,0')   # 2026-12-14 user: zig-zag, 1.5 m apart
add('Z2_zigzag20',        (5, 0.0, 0), (15, 0.0, 0), '8,0.4,0.5,0;10,-0.4,0.5,0;12,0.4,0.5,0')    # 2026-12-14 user: zig-zag, 2.0 m apart
# 2026-12-14 user sketch (photo 01:23): small box centre 2.9 m, box on the left 4.3 m, small item 5.2 m, cupboard on the RIGHT wall
# 4.8-6.1 m, goal 8.4 m. Sizes/positions SCALED FROM THE SKETCH (corridor 3 m wide) = estimates. 3 identical copies = 3 repeats.
add('K1_sketch_a',        (4, 0.0, 0), (12.4, 0.0, 0), '6.86,-0.13,0.25,0;8.28,0.60,0.40,0;8.28,1.00,0.40,0;9.21,0.08,0.15,0;9.07,-1.22,0.56,0;9.46,-1.22,0.56,0;9.85,-1.22,0.56,0')
add('K1_sketch_b',        (4, 0.0, 0), (12.4, 0.0, 0), '6.86,-0.13,0.25,0;8.28,0.60,0.40,0;8.28,1.00,0.40,0;9.21,0.08,0.15,0;9.07,-1.22,0.56,0;9.46,-1.22,0.56,0;9.85,-1.22,0.56,0')
add('K1_sketch_c',        (4, 0.0, 0), (12.4, 0.0, 0), '6.86,-0.13,0.25,0;8.28,0.60,0.40,0;8.28,1.00,0.40,0;9.21,0.08,0.15,0;9.07,-1.22,0.56,0;9.46,-1.22,0.56,0;9.85,-1.22,0.56,0')
# 2026-12-14 K2 = K1 with the cupboard 0.755 m deep -> gap small item <-> cupboard = 0.75 m (robot 0.60 wide); 3 copies = 3 repeats
add('K2_gap075_a',        (4, 0.0, 0), (12.4, 0.0, 0), '6.86,-0.13,0.25,0;8.28,0.60,0.40,0;8.28,1.00,0.40,0;9.21,0.08,0.15,0;9.1675,-1.1225,0.755,0;9.7525,-1.1225,0.755,0')
add('K2_gap075_b',        (4, 0.0, 0), (12.4, 0.0, 0), '6.86,-0.13,0.25,0;8.28,0.60,0.40,0;8.28,1.00,0.40,0;9.21,0.08,0.15,0;9.1675,-1.1225,0.755,0;9.7525,-1.1225,0.755,0')
add('K2_gap075_c',        (4, 0.0, 0), (12.4, 0.0, 0), '6.86,-0.13,0.25,0;8.28,0.60,0.40,0;8.28,1.00,0.40,0;9.21,0.08,0.15,0;9.1675,-1.1225,0.755,0;9.7525,-1.1225,0.755,0')
if sys.argv[1] == 'list': print(' '.join(S))
else:
    (sa, ss, sh), (ga, gs, gh), ob, tmo = S[sys.argv[2]]
    sx, sy, syaw = P(sa, ss, sh); gx, gy, gyaw = P(ga, gs, gh)
    print(f'SX={sx:.3f} SY={sy:.3f} SYAW={syaw:.4f} GX={gx:.3f} GY={gy:.3f} GYAW={gyaw:.4f} OBST="{ob}" TMO={tmo}')
