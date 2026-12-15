"""OFFLINE per-run analysis of one experiment bag (record_run.sh). usage: python3 run_ana.py BAG [OUT.png]
Prints run time, speed, stops, back-ups, collision-monitor changes, radar/wheel, slip, battery; plots path + scan points (corridor coords)."""
import sys, math, numpy as np, rosbag2_py, rclpy.duration, tf2_ros
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rclpy.time import Time
U = 0.1187; EX, EY = 9.21, 0.20
def cor(X, Y): dx, dy = X-EX, Y-EY; return dx*math.cos(U)+dy*math.sin(U), -dx*math.sin(U)+dy*math.cos(U)
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = ['/tf', '/tf_static', '/odom', '/scan', '/radar/twist', '/slip_ratio', '/collision_monitor_state', '/navigate_to_pose/_action/status',
        '/sensors/core_left', '/amcl_pose', '/cmd_vel_nav', '/flc/delta_d']
r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in want if t in types]))
buf = tf2_ros.Buffer(rclpy.duration.Duration(seconds=900)); O = []; RAD = []; SL = []; CM = []; ST = []; V = []; SC = []; AM = []; DD = []; nscan = 0
while r.has_next():
    tp, data, t = r.read_next(); t /= 1e9; m = deserialize_message(data, get_message(types[tp]))
    if tp in ('/tf', '/tf_static'):
        for tr in m.transforms: (buf.set_transform_static if tp == '/tf_static' else buf.set_transform)(tr, 'bag')
    elif tp == '/odom':
        try: tf = buf.lookup_transform('map', 'base_footprint', Time()); a, s = cor(tf.transform.translation.x, tf.transform.translation.y); q = tf.transform.rotation
        except Exception: continue
        O.append((t, m.twist.twist.linear.x, m.twist.twist.angular.z, a, s, math.degrees(math.atan2(2*q.w*q.z, 1-2*q.z*q.z)-U)))
    elif tp == '/scan':
        nscan += 1
        if nscan % 5: continue
        try: tf = buf.lookup_transform('map', m.header.frame_id, Time.from_msg(m.header.stamp))
        except Exception: continue
        rg = np.array(m.ranges); an = m.angle_min + np.arange(len(rg))*m.angle_increment; ok = np.isfinite(rg) & (rg > 0.3) & (rg < 4.0)
        q = tf.transform.rotation; yw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z); px, py = tf.transform.translation.x, tf.transform.translation.y
        a, s = cor(px + rg[ok]*np.cos(an[ok]+yw), py + rg[ok]*np.sin(an[ok]+yw)); SC.append(np.c_[np.full(len(a), t), a, s])
    elif tp == '/radar/twist': RAD.append((t, m.twist.twist.linear.x))
    elif tp == '/slip_ratio': SL.append((t, m.data))
    elif tp == '/flc/delta_d': DD.append((t, m.data))
    elif tp == '/collision_monitor_state': CM.append((t, m.action_type, m.polygon_name))
    elif tp == '/navigate_to_pose/_action/status':
        for s_ in m.status_list: ST.append((t, s_.status))
    elif tp == '/sensors/core_left': V.append((t, m.state.voltage_input))
    elif tp == '/amcl_pose': c = m.pose.covariance; AM.append((t, math.sqrt(c[0]), math.sqrt(c[7]), math.degrees(math.sqrt(c[35]))))
O = np.array(O); RAD = np.array(RAD); SL = np.array(SL) if SL else np.zeros((0, 2)); V = np.array(V)
ex = [t for t, s in ST if s == 2]; fin = [(t, s) for t, s in ST if s in (4, 5, 6)]
t0 = ex[0] if ex else O[0, 0]; t1, res = (fin[-1] if fin else (O[-1, 0], 0)); RES = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(res, '?')
R = O[(O[:, 0] >= t0) & (O[:, 0] <= t1)]; T = R[:, 0]-t0; v = R[:, 1]; w = R[:, 2]
dist = np.trapz(np.abs(v), R[:, 0]); fwd = np.trapz(np.clip(v, 0, None), R[:, 0]); back = np.trapz(np.clip(-v, 0, None), R[:, 0])
print(f'{sys.argv[1].rstrip("/").split("/")[-1]}: {RES} in {t1-t0:.1f} s | along {R[0,3]:.2f} -> {R[-1,3]:.2f} m (side {R[-1,4]:+.2f}, heading {R[-1,5]:+.1f} deg)')
print(f'  driven {dist:.2f} m (fwd {fwd:.2f}, back {back:.2f}); avg {(R[-1,3]-R[0,3])/(t1-t0):.3f} m/s along; time at v>0.30: {np.sum(np.diff(R[:,0])[v[:-1]>0.30]):.1f} s; v max {v.max():.2f}')
def blocks(mask, minlen):
    idx = np.where(mask)[0]; out = []
    for b in (np.split(idx, np.where(np.diff(idx) > 2)[0]+1) if len(idx) else []):
        if len(b) and T[b[-1]]-T[b[0]] >= minlen: out.append(b)
    return out
st = blocks((np.abs(v) < 0.02) & (np.abs(w) < 0.10), 1.0); print(f'  stops >=1 s: {len(st)}' + ''.join(f'\n    {T[b[0]]:5.1f}-{T[b[-1]]:5.1f} s ({T[b[-1]]-T[b[0]]:.1f} s) at along {R[b[0],3]:.2f} side {R[b[0],4]:+.2f}' for b in st))
sp = blocks((np.abs(v) < 0.05) & (np.abs(w) >= 0.10), 1.5); print(f'  turning on the spot >=1.5 s: {len(sp)}' + ''.join(f'\n    {T[b[0]]:5.1f}-{T[b[-1]]:5.1f} s at along {R[b[0],3]:.2f}' for b in sp))
bk = blocks(v < -0.03, 0.3); print(f'  reversing: {len(bk)}' + ''.join(f'\n    {T[b[0]]:5.1f}-{T[b[-1]]:5.1f} s, {np.trapz(-v[b[0]:b[-1]+1], R[b[0]:b[-1]+1,0]):.2f} m at along {R[b[0],3]:.2f} side {R[b[0],4]:+.2f}' for b in bk))
print('  collision monitor:', ', '.join(f'{t-t0:.1f}s {["none","stop","slow","limit","approach"][a] if a < 5 else a} {n}' for t, a, n in CM) or 'no change')
rv = np.interp(R[:, 0], RAD[:, 0], RAD[:, 1]); straight = np.abs(w) < 0.10
for lo, hi in ((0.05, 0.2), (0.2, 0.3), (0.3, 0.6)):
    k = straight & (v >= lo) & (v < hi)
    if k.sum() > 10: print(f'  radar/wheel at {lo:.2f}-{hi:.2f} m/s: {np.sum(rv[k])/np.sum(v[k]):.2f} ({np.sum(np.diff(R[:,0])[k[:-1]]):.1f} s)')
k = (SL[:, 0] >= t0) & (SL[:, 0] <= t1)
if k.sum():
    sv = np.interp(SL[k, 0], O[:, 0], O[:, 1]); kk = sv > 0.30
    print(f'  slip_ratio while v>0.30: mean {np.mean(SL[k][kk,1]):+.3f}, p95 |slip| {np.percentile(np.abs(SL[k][kk,1]),95):.3f} (n {kk.sum()})')
if DD:
    D = np.array(DD); k = (D[:, 0] >= t0) & (D[:, 0] <= t1); print(f'  FLC delta_d: max |{np.max(np.abs(D[k,1])):.3f}|, time |dd|>0.005: {np.sum(np.abs(D[k,1])>0.005)/max(k.sum(),1)*(t1-t0):.1f} s')
k = (V[:, 0] >= t0) & (V[:, 0] <= t1); print(f'  battery {V[k][0,1]:.1f} -> {V[k][-1,1]:.1f} V (min {V[k,1].min():.1f})')
if AM: a = [x for x in AM if x[0] <= t1][-1]; print(f'  AMCL sd at end: along/x {a[1]:.2f} y {a[2]:.2f} m, {a[3]:.1f} deg')
if len(sys.argv) > 2:
    S = np.vstack(SC); S = S[(S[:, 0] >= t0) & (S[:, 0] <= t1)]
    fig, ax = plt.subplots(figsize=(4.5, 10)); ax.scatter(S[:, 2], S[:, 1], s=0.5, c='0.6', label='camera points')
    ax.plot(R[:, 4], R[:, 3], 'b-', lw=1.5, label='robot path')
    for b in st: ax.plot(R[b[0], 4], R[b[0], 3], 'o', mfc='none', mec='orange', ms=9)
    for b in bk: ax.plot(R[b[0], 4], R[b[0], 3], 'rx', ms=9, mew=2)
    ax.axvline(1.5, c='k'); ax.axvline(-1.5, c='k'); ax.set_xlim(1.9, -1.9); ax.set_ylim(R[0, 3]-0.5, R[-1, 3]+1); ax.set_aspect('equal')
    ax.set_xlabel('side [m] (+ left)'); ax.set_ylabel('along corridor from lab end [m]'); ax.set_title(sys.argv[1].rstrip('/').split('/')[-1][16:] + f'\n{RES} {t1-t0:.0f} s, o stop, x reverse', fontsize=9)
    ax.grid(alpha=.3); plt.tight_layout(); plt.savefig(sys.argv[2], dpi=90)
