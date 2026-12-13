"""2026-12-13: one row per scenario, one column per variant: OK/-- + time (s) + back-ups.  usage: compare.py TAG [TAG...]
Uses summary.py output (run per tag)."""
import re, subprocess, sys
tags = sys.argv[1:]; res = {}
for t in tags:
    out = subprocess.run([sys.executable, 'summary.py', t], capture_output=True, text=True).stdout
    for line in out.splitlines():
        m = re.match(r'(OK |BAD) (\S+)\s+(\S+)\s+(\d+) s \| standing\s+(\S+) s \| back-ups (\S+)', line)
        if m:
            ok, n, r, tt, st, bu = m.groups()
            res.setdefault(n, {})[t] = ('ok ' if ok == 'OK ' else '-- ') + f'{int(tt):3d}s b{bu}'
names = list(res)
print(f'{"scenario":26s} ' + ' '.join(f'{t:>12s}' for t in tags))
for n in names:
    print(f'{n:26s} ' + ' '.join(f'{res[n].get(t, ""):>12s}' for t in tags))
for t in tags:
    v = [res[n][t] for n in names if t in res[n]]
    print(f'{t}: {sum(x.startswith("ok") for x in v)}/{len(v)} OK')
