"""All 11 experiment runs of 2026-12-15: paths over the course (camera points of baseline 3) + per-run bars. usage: python3 overview_plot.py"""
import math, numpy as np, rosbag2_py, rclpy.duration, tf2_ros
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rclpy.time import Time
B = '/home/roshan/vesc_ws/direction_test/bags/'; OUT = '/home/roshan/vesc_ws/direction_test/experiments_1215/'
U = 0.1187; EX, EY = 9.21, 0.20
def cor(X, Y): dx, dy = X-EX, Y-EY; return dx*math.cos(U)+dy*math.sin(U), -dx*math.sin(U)+dy*math.cos(U)
RUNS = [('B1', '20261215_191551_baseline_run1'), ('B2', '20261215_193034_baseline_run2'), ('B3', '20261215_193627_baseline_run3'),
        ('T1-1', '20261215_194412_t1_run1'), ('T1-2', '20261215_194805_t1_run2'), ('T1-3', '20261215_195412_t1_run3'),
        ('IT2-1', '20261215_200058_it2_run1'), ('IT2-2', '20261215_200615_it2_run2'), ('IT2-3', '20261215_201001_it2_run3'),
        ('Tape-1', '20261215_202457_it2_runtyre1'), ('Tape-2', '20261215_203312_it2_runtyre2')]
COL = {'B': '#4C72B0', 'T': '#DD8452', 'I': '#55A868', 'Ta': '#8172B3'}
def col(n): return COL['Ta'] if n.startswith('Ta') else COL[n[0]]
paths = {}; course = None
for name, bag in RUNS:
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=B+bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/odom', '/navigate_to_pose/_action/status'] + (['/scan'] if name == 'B3' else [])))
    buf = tf2_ros.Buffer(rclpy.duration.Duration(seconds=900)); P = []; S = []; run = False; done = False; k = 0
    while r.has_next() and not done:
        tp, data, t = r.read_next(); m = deserialize_message(data, get_message(types[tp]))
        if tp in ('/tf', '/tf_static'):
            for tr in m.transforms: (buf.set_transform_static if tp == '/tf_static' else buf.set_transform)(tr, 'bag')
        elif tp.startswith('/navigate'):
            st = {bytes(s.goal_info.goal_id.uuid): s.status for s in m.status_list}
            if not run:
                gid = next((g for g, s in st.items() if s == 2), None); run = gid is not None
            elif st.get(gid) in (4, 5, 6): done = True
        elif run and tp == '/odom':
            try: tf = buf.lookup_transform('map', 'base_footprint', Time()); P.append(cor(tf.transform.translation.x, tf.transform.translation.y))
            except Exception: pass
        elif run and tp == '/scan':
            k += 1
            if k % 3: continue
            try: tf = buf.lookup_transform('map', m.header.frame_id, Time())
            except Exception: continue
            rg = np.array(m.ranges); an = m.angle_min + np.arange(len(rg))*m.angle_increment; ok = np.isfinite(rg) & (rg > 0.3) & (rg < 4.0)
            q = tf.transform.rotation; yw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z); px, py = tf.transform.translation.x, tf.transform.translation.y
            S.append(np.c_[cor(px + rg[ok]*np.cos(an[ok]+yw), py + rg[ok]*np.sin(an[ok]+yw))])
    paths[name] = np.array(P)
    if S: course = np.vstack(S)
    print(name, len(P), 'poses')
# per-run numbers from run_ana.py (RADAR_TRACTION_RECORD.md N37-N47)
T = {'B1': 79.3, 'B2': 72.6, 'B3': 51.8, 'T1-1': 61.8, 'T1-2': 80.9, 'T1-3': 79.4, 'IT2-1': 58.0, 'IT2-2': 67.2, 'IT2-3': 55.5, 'Tape-1': 59.1, 'Tape-2': 55.6}
BU = {'B1': 1, 'B2': 1, 'B3': 0, 'T1-1': 1, 'T1-2': 2, 'T1-3': 2, 'IT2-1': 0, 'IT2-2': 1, 'IT2-3': 0, 'Tape-1': 0, 'Tape-2': 0}
RW = {'B1': .97, 'B2': .97, 'B3': .98, 'T1-1': .97, 'T1-2': .96, 'T1-3': .96, 'IT2-1': .97, 'IT2-2': .96, 'IT2-3': .97, 'Tape-1': .97, 'Tape-2': .98}
SL = {'B1': .093, 'B2': .062, 'B3': .048, 'T1-1': .051, 'T1-2': .056, 'T1-3': .069, 'IT2-1': .057, 'IT2-2': .079, 'IT2-3': .067, 'Tape-1': .073, 'Tape-2': .038}
fig = plt.figure(figsize=(13, 9)); ax = fig.add_axes([0.04, 0.07, 0.3, 0.88])
if course is not None: ax.scatter(course[:, 1], course[:, 0], s=0.4, c='0.65', label='obstacles / walls (camera, B3)')
for n, p in paths.items():
    if len(p): ax.plot(p[:, 1], p[:, 0], '-', c=col(n), lw=1, alpha=.85)
for lab, c in (('Baseline', COL['B']), ('T1', COL['T']), ('IT2', COL['I']), ('IT2 + taped tyres', COL['Ta'])): ax.plot([], [], c=c, label=lab)
ax.axvline(1.5, c='k', lw=1); ax.axvline(-1.5, c='k', lw=1); ax.set_xlim(1.8, -1.8); ax.set_ylim(0, 17); ax.set_aspect('equal')
ax.set_xlabel('side [m] (+ left)'); ax.set_ylabel('along corridor from lab end [m]'); ax.legend(fontsize=7, loc='lower right'); ax.set_title('Paths, 11 runs (goal 16 m)', fontsize=10); ax.grid(alpha=.3)
names = list(T); x = np.arange(len(names)); cs = [col(n) for n in names]
for i, (D, lab, fmt) in enumerate(((T, 'run time [s]', '{:.0f}'), (BU, 'back-ups [count]', '{:.0f}'), (RW, 'radar / wheel speed at > 0.3 m/s', '{:.2f}'), (SL, 'mean slip ratio at > 0.3 m/s', '{:.3f}'))):
    a = fig.add_axes([0.42, 0.07 + (3-i)*0.235, 0.56, 0.18]); v = [D[n] for n in names]; a.bar(x, v, color=cs)
    for xi, vi in zip(x, v): a.text(xi, vi, fmt.format(vi), ha='center', va='bottom', fontsize=7)
    a.set_ylabel(lab, fontsize=8); a.set_xticks(x); a.set_xticklabels(names if i == 3 else [''] * len(names), fontsize=8); a.grid(axis='y', alpha=.3)
    if D is RW: a.set_ylim(0.9, 1.0)
plt.savefig(OUT + 'overview_all_runs.png', dpi=110); print('saved')
