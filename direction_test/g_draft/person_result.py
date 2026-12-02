import sys, numpy as np
P = np.array([list(map(float, l.split(','))) for l in open(sys.argv[1]) if l.strip()]); B = np.array([list(map(float, l.split(','))) for l in open(sys.argv[2]) if l.strip()])
act = P[P[:, 2] == 1]; g = act[:, 3][np.isfinite(act[:, 3])]
v = B[:, 1]; t = B[:, 0]
print(f'{sys.argv[3]}: {sys.argv[4][:52]}')
if len(g): print(f'   smallest gap robot-front -> person: {g.min():+.2f} m' + ('   *** COLLISION ***' if g.min() <= 0.0 else '   (no contact)'))
else: print('   person never directly in front')
