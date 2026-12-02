"""make the NEW Nav2 params from the robot's current file: costmaps read /scan_costmap (scan_cleaner),
inf = free (inf_is_valid), mark up to OBST m, clear from RTMIN m.  Collision monitor untouched.
usage: make_new_params.py IN OUT RTMIN OBST"""
import re, sys
src, dst, rtmin, obst = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
lines = open(src).read().split('\n'); out = []; in_cm = False; changed = 0
for ln in lines:
    if re.match(r'^\S', ln): in_cm = ln.startswith('collision_monitor')
    if not in_cm and re.match(r'^\s+topic: /scan(\s|$)', ln):
        ind = ln[:len(ln) - len(ln.lstrip())]
        out.append(f'{ind}topic: /scan_costmap           # scan_cleaner output (flicker removed, NaN -> inf = free)')
        out.append(f'{ind}inf_is_valid: true             # inf = "nothing seen up to range_max" -> clears old marks'); changed += 1; continue
    if not in_cm and re.match(r'^\s+obstacle_max_range: 4.0', ln):
        out.append(re.sub(r'4\.0.*', f'{obst}                 # must stay below range_max 4.0 (inf -> 3.9999 must not mark)', ln)); continue
    if not in_cm and re.match(r'^\s+raytrace_min_range: 0.0', ln):
        out.append(re.sub(r'0\.0.*', f'{rtmin}', ln)); continue
    out.append(ln)
open(dst, 'w').write('\n'.join(out)); print('costmap scan sources changed:', changed)
