"""LISTEN ONLY (live, 2026-12-13 dry run): /slip_ratio + /flc/delta_d + /odom + /radar/ego_velocity at 10 Hz -> CSV. usage: flc_live.py SECONDS OUT.csv"""
import sys, time, rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
rclpy.init(); n = rclpy.create_node('claude_listen_flc_live'); st = {'v': float('nan'), 'w': float('nan'), 'r': float('nan'), 's': float('nan'), 'dd': float('nan'), 'ddmax': 0.0}
def odom(m): st['v'], st['w'] = m.twist.twist.linear.x, m.twist.twist.angular.z
def dd(m): st['dd'] = m.data; st['ddmax'] = max(st['ddmax'], m.data)
n.create_subscription(Odometry, '/odom', odom, 10)
n.create_subscription(Float64, '/radar/ego_velocity', lambda m: st.__setitem__('r', m.data), 10)
n.create_subscription(Float64, '/slip_ratio', lambda m: st.__setitem__('s', m.data), 10)
n.create_subscription(Float64, '/flc/delta_d', dd, 50)
f = open(sys.argv[2], 'w', buffering=1); f.write('t,odom_v,odom_w,radar_v,slip,delta_d,delta_d_max_since_last\n')
end = time.monotonic() + float(sys.argv[1]); nxt = time.monotonic()
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.01)
    if time.monotonic() >= nxt:
        f.write(f"{time.time():.2f},{st['v']:.4f},{st['w']:.4f},{st['r']:.4f},{st['s']:.4f},{st['dd']:.5f},{st['ddmax']:.5f}\n"); st['ddmax'] = 0.0; nxt += 0.1
