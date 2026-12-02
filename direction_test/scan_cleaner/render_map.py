#!/usr/bin/env python3
"""Draw Nav2's global costmap like RViz shows it (map + costmap displays), rebuilt from a bag,
zoomed on the robot, with explanation labels.
usage: render_map.py BAG HH:MM:SS OUT.png [old|new]"""
import datetime, math, os, sys
import numpy as np
import rosbag2_py
from PIL import Image, ImageDraw, ImageFont
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from scipy import ndimage
from tf2_ros import Buffer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scan_cleaner import ScanCleanerCore

BAG, HMS, OUT = sys.argv[1:4]; MODE = sys.argv[4] if len(sys.argv) > 4 else 'old'
MAPF = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAPF, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split())
PGM = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)[::-1]           # row 0 = lowest y
MAPV = np.where(PGM > 250, 0, np.where(PGM < 100, 100, -1)).astype(np.int16)  # occupancy: 0 free, 100 wall, -1 unknown

r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=BAG), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
buf = Buffer(cache_time=Duration(seconds=3600)); scans = []
while r.has_next():
    topic, data, ts = r.read_next()
    if topic in ('/tf', '/tf_static'):
        for t in deserialize_message(data, get_message(types[topic])).transforms:
            (buf.set_transform_static if topic == '/tf_static' else buf.set_transform)(t, 'bag')
    elif topic == '/scan':
        scans.append(deserialize_message(data, get_message(types[topic])))
d0 = datetime.datetime.fromtimestamp(scans[0].header.stamp.sec)
hh, mm, ss = map(int, HMS.split(':')); TSNAP = d0.replace(hour=hh, minute=mm, second=ss).timestamp()

def pose(target, frame, stamp):
    try:
        tf = buf.lookup_transform(target, frame, stamp).transform; q = tf.rotation
        return tf.translation.x, tf.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    except Exception:
        return None

# ---- obstacle layer replay (Nav2 rules, global costmap: 1 Hz, newest scan) ----
obst = np.zeros((H, W), bool); core = ScanCleanerCore(confirm_frames=2)
obst_max, rt_min, inf_valid = (4.0, 0.0, False) if MODE == 'old' else (3.5, 1.0, True)
t_g = -1e9; robot = None
for s in scans:
    t = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
    if t > TSNAP: break
    st = Time.from_msg(s.header.stamp); Tm = pose('map', s.header.frame_id, st)
    rg = np.array(s.ranges, float)
    if MODE == 'new':
        rg, _, _ = core.process(rg, s.angle_min, s.angle_increment, s.range_min, s.range_max, pose('odom', s.header.frame_id, st))
    if Tm is None or t - t_g < 1.0: continue
    t_g = t; robot = pose('map', 'base_footprint', st)
    x0, y0, yaw = Tm; a = yaw + s.angle_min + np.arange(len(rg)) * s.angle_increment
    fin = np.isfinite(rg) & (rg >= s.range_min) & (rg < s.range_max)
    end = np.where(fin, rg, np.nan)
    if inf_valid: end = np.where(np.isposinf(rg), s.range_max - 1e-4, end)
    use = np.isfinite(end); S = np.arange(rt_min, 5.0, RES / 2)[None, :]
    if use.any():
        m = S < (end[use][:, None] - RES); A = a[use][:, None]
        xs = (x0 + S * np.cos(A))[m]; ys = (y0 + S * np.sin(A))[m]
        c = ((xs - OX) / RES).astype(int); rr = ((ys - OY) / RES).astype(int); ok = (c >= 0) & (c < W) & (rr >= 0) & (rr < H)
        obst[rr[ok], c[ok]] = False
    mk = fin & (rg <= obst_max)
    c = ((x0 + rg[mk] * np.cos(a[mk]) - OX) / RES).astype(int); rr = ((y0 + rg[mk] * np.sin(a[mk]) - OY) / RES).astype(int)
    ok = (c >= 0) & (c < W) & (rr >= 0) & (rr < H); obst[rr[ok], c[ok]] = True

# ---- costmap = static walls + obstacle marks, inflated (inscribed 0.162, radius 0.8, factor 3.0) ----
lethal = (MAPV == 100) | obst
dist = ndimage.distance_transform_edt(~lethal) * RES
cost = np.zeros((H, W), np.int32)
infl = (dist > 0.162) & (dist <= 0.8)
cost[infl] = (252 * np.exp(-3.0 * (dist[infl] - 0.162))).astype(np.int32)
cost[(dist > 0) & (dist <= 0.162)] = 253; cost[lethal] = 254
unknown = MAPV == -1
cost[unknown & (cost < 253)] = 255                                       # inflate_unknown false
occ = np.where(cost == 0, 0, np.where(cost == 253, 99, np.where(cost == 254, 100, np.where(cost == 255, -1, 1 + (97 * (cost - 1)) // 251))))

def map_rgb(v):      # RViz "map" palette
    g = np.clip(255 - (255 * np.clip(v, 0, 100)) // 100, 0, 255)
    rgb = np.stack([g, g, g], -1).astype(float); rgb[v == -1] = (0x70, 0x89, 0x86); return rgb
def cost_rgba(v):    # RViz "costmap" palette
    rgb = np.zeros(v.shape + (3,)); al = np.ones(v.shape)
    n = (v >= 1) & (v <= 98); vv = (255 * v[n]) // 100; rgb[n] = np.stack([vv, 0 * vv, 255 - vv], -1)
    rgb[v == 99] = (0, 255, 255); rgb[v == 100] = (255, 0, 255); rgb[v == -1] = (0x70, 0x89, 0x86); al[v == 0] = 0
    return rgb, al

# ---- render in the corridor frame: robot at the bottom, looking UP the corridor (like the screenshot) ----
C = 0.1187; U = np.array([math.cos(C), math.sin(C)]); V = np.array([-math.sin(C), math.cos(C)]); END = np.array([9.21, 0.20])
PX = 0.0125                                       # metres per pixel
ALONG = (-0.6, 5.4); LAT = (-2.2, 2.2)
hp, wp = int((ALONG[1] - ALONG[0]) / PX), int((LAT[1] - LAT[0]) / PX)
vv, uu = np.mgrid[0:hp, 0:wp]
al_ = ALONG[1] - (vv + 0.5) * PX; la_ = LAT[1] - (uu + 0.5) * PX            # up = forward, left = +lateral
mx = END[0] + al_ * U[0] + la_ * V[0]; my = END[1] + al_ * U[1] + la_ * V[1]
ci = np.clip(((mx - OX) / RES).astype(int), 0, W - 1); ri = np.clip(((my - OY) / RES).astype(int), 0, H - 1)
bg = np.full((hp, wp, 3), 48.0)
img = bg * 0.3 + map_rgb(MAPV[ri, ci]) * 0.7                               # Map display, alpha 0.7
crgb, cal = cost_rgba(occ[ri, ci]); a7 = 0.7 * cal[..., None]
img = img * (1 - a7) + crgb * a7                                           # costmap display, alpha 0.7
pic = Image.fromarray(img.clip(0, 255).astype(np.uint8))
dr = ImageDraw.Draw(pic)
def to_px(x, y):
    d = np.array([x, y]) - END; a, l = d @ U, d @ V
    return (LAT[1] - l) / PX, (ALONG[1] - a) / PX
if robot:
    bx, by, byaw = robot
    fp = [(0.162, 0.30), (0.162, -0.30), (-0.498, -0.30), (-0.498, 0.30)]
    pts = [to_px(bx + fx * math.cos(byaw) - fy * math.sin(byaw), by + fx * math.sin(byaw) + fy * math.cos(byaw)) for fx, fy in fp]
    dr.polygon(pts, outline=(40, 90, 255), fill=(60, 110, 230)); dr.line([to_px(bx, by), to_px(bx + 0.5 * math.cos(byaw), by + 0.5 * math.sin(byaw))], fill=(255, 255, 255), width=3)

# ---- numbered markers on the map + legend on the right ----
SC = 1.6
pic = pic.resize((int(wp * SC), int(hp * SC)), Image.NEAREST); wq, hq = pic.size
FONT = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 17); FB = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 18)
FN = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 16)
LW = 600; canvas = Image.new('RGB', (wq + LW, max(hq, 980)), (255, 255, 255)); canvas.paste(pic, (0, 0)); d = ImageDraw.Draw(canvas)
def cell_px(a, l): return ((LAT[1] - l) / PX * SC, (ALONG[1] - a) / PX * SC)
def marker(n, p):
    x, y = p; d.ellipse([x - 13, y - 13, x + 13, y + 13], fill=(255, 255, 255), outline=(0, 0, 0), width=2)
    d.text((x, y), str(n), font=FN, fill=(0, 0, 0), anchor='mm')
ITEMS = []
def item(title, lines, target): ITEMS.append((title, lines, target))
item('Grey-green = unknown', ['never mapped (outside the corridor).', 'Nav2 is not allowed to drive there.'], cell_px(2.2, 2.05))
item('Magenta line = wall', ['black wall from your saved map,', 'Nav2 colours it "lethal" (magenta).'], cell_px(1.2, 1.63))
item('Cyan band = touch zone', ['robot centre here -> its body would', 'touch the wall (16 cm).'], cell_px(1.2, 1.40))
item('Red -> purple -> blue = keep-away glow', ['cost fading from 16 cm out to 80 cm', 'from any wall or dot.'], cell_px(1.2, 1.05))
item('Light grey (no colour) = zero cost', ['the lane where Nav2 wants to drive', '(1.4 m wide when there are no dots).'], cell_px(4.9, 0.25))
marks = np.argwhere(obst & (ndimage.distance_transform_edt(~(MAPV == 100)) * RES >= 0.35))
best = None
for rr, cc in marks:
    x, y = OX + (cc + .5) * RES, OY + (rr + .5) * RES; dd = np.array([x, y]) - END; a, l = dd @ U, dd @ V
    if 1.0 < a < 3.0 and abs(l) < 0.9 and (best is None or a < best[0]): best = (a, l)
if best:
    item('Fake camera dots = danger bubbles', ['flicker Nav2 never erases. Each dot gets', 'cyan + glow = a bubble ~1.6 m wide', 'right in the lane -> the path bends.'], cell_px(best[0] - 0.25, best[1] - 0.25))
item('Blobs near the walls', ['real walls/door frames seen 20-30 cm off', '(robot position on the map was 20 cm off)', '+ flicker. They narrow the lane.'], cell_px(3.4, -1.05))
if robot:
    ra = (np.array(robot[:2]) - END) @ U; rl = (np.array(robot[:2]) - END) @ V
    item('Blue = the robot, white line = heading', ['standing 0.7 m from the end wall,', 'looking up the corridor.'], cell_px(ra - 0.25, rl - 0.45))
item('End wall', ['start of your mapped corridor.'], cell_px(-0.05, 0.9))
y = 20
for n, (title, lines, target) in enumerate(ITEMS, 1):
    marker(n, target)
    tx = wq + 60; d.ellipse([tx - 46, y - 2, tx - 20, y + 24], fill=(255, 255, 255), outline=(0, 0, 0), width=2); d.text((tx - 33, y + 11), str(n), font=FN, fill=(0, 0, 0), anchor='mm')
    d.text((tx, y), title, font=FB, fill=(20, 20, 20))
    for i, ln in enumerate(lines): d.text((tx, y + 24 + 21 * i), ln, font=FONT, fill=(70, 70, 70))
    y += 34 + 21 * len(lines) + 12
sx, sy = 20, hq - 34; d.rectangle([sx, sy, sx + 1.0 / PX * SC, sy + 8], fill=(255, 255, 255), outline=(0, 0, 0)); d.text((sx, sy - 24), '1 m', font=FB, fill=(255, 255, 255))
canvas = canvas.crop((0, 0, canvas.size[0], max(hq, y + 40))); d = ImageDraw.Draw(canvas)
d.text((wq + 20, canvas.size[1] - 30), f'Rebuilt from the recording at {datetime.datetime.fromtimestamp(TSNAP):%H:%M:%S} ({MODE.upper()} camera scan)', font=FONT, fill=(120, 120, 120))
canvas.save(OUT); print('saved', OUT, canvas.size, 'obstacle marks', int(obst.sum()))
