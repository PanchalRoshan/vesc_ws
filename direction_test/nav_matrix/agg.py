"""2026-12-14 SIM: aggregate nav_matrix logs per variant. usage: agg.py 'LABEL=TAG1,TAG2' ... [--sc SCEN_REGEX]
Prints drives, reached goal, back-ups, reversing s, touches (drives with any gap 0.00), deepest-touch-free min gap, avg time.
Drives whose Nav2 never planned (plans 0 = simulator start-up glitch) are skipped and counted separately."""
import glob, re, sys
sc = re.compile(sys.argv[sys.argv.index('--sc') + 1]) if '--sc' in sys.argv else re.compile('.')
args = [a for a in sys.argv[1:] if '=' in a]
print(f"{'variant':34s} drives  goal  back-ups  reversing  touch-drives  avg-time  glitch")
for a in args:
    label, tags = a.split('=', 1); D = dict(n=0, ok=0, b=0, rev=0, touch=0, t=0.0, glitch=0); per = {}
    for tag in tags.split(','):
        for f in glob.glob(f'logs/*__{tag}.log'):
            s = f.split('/')[-1].rsplit(f'__{tag}.log', 1)[0]
            if not sc.search(s): continue
            L = open(f).read().split('\n')
            if len(L) < 4 or 'plans' not in L[0]: continue
            if re.search(r'plans\s+0,', L[0]): D['glitch'] += 1; continue
            D['n'] += 1; ok = 'SUCCEEDED' in L[0]; D['ok'] += ok
            D['b'] += int(re.search(r'back-ups (\d+)', '\n'.join(L)).group(1)); D['rev'] += int(re.search(r'reversing\s+(\d+)s', L[0]).group(1))
            D['touch'] += 'gap 0.00' in L[1]; D['t'] += float(re.search(r'(SUCCEEDED|CANCELED|ABORTED|FAILED)\s+(\d+)s', L[0]).group(2))
            per.setdefault(s, []).append(('ok' if ok else '--') + ('T' if 'gap 0.00' in L[1] else ''))
    if D['n'] == 0: print(f'{label:34s} (no drives)'); continue
    print(f"{label:34s} {D['n']:6d} {D['ok']:5d} {D['b']:9d} {D['rev']:9d} s {D['touch']:11d} {D['t'] / D['n']:8.0f} s {D['glitch']:6d}")
    if '-v' in sys.argv:
        bad = {s: v for s, v in per.items() if any(x != 'ok' for x in v)}
        if bad: print('      not clean: ' + ', '.join(f'{s} {"/".join(v)}' for s, v in sorted(bad.items())))
