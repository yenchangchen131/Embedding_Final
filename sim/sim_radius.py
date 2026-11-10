# Which changes widen the catch radius? Physical car model, landing offsets out to 70 cm.
import sys, numpy as np
import sim_e2e as base
from sim_physics import Car, BASE

CFG = {
  '基準（開口 35 cm、基線 30 cm、25 fps、11.1 V）': {},
  '開口 45 cm（容許 19 cm）、車重 +0.1 kg': dict(accept=0.19, mass=2.3),
  '攝影機 60 fps（OV5640）': dict(fps=60),
  '基線 40 cm（箱子寬一點）': dict(B=0.40),
  '馬達電池 4S（14.8 V）': dict(vbat=14.8),
  '車重減到 1.6 kg': dict(mass=1.6),
  '組合：開口45＋基線40＋60fps＋4S': dict(accept=0.19, mass=2.3, B=0.40, fps=60, vbat=14.8),
  '組合＋丟高一點（最高點再高 0.4 m）': dict(accept=0.19, mass=2.3, B=0.40, fps=60, vbat=14.8, apex_add=0.4),
}
bins = [(0, .1), (.1, .2), (.2, .3), (.3, .4), (.4, .5), (.5, .6), (.6, .7)]
N = int(sys.argv[1]) if len(sys.argv) > 1 else 200
print('落點離桶子原位 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in bins))
for name, ch in CFG.items():
    P = dict(BASE, **ch); rng = np.random.default_rng(1); row = []
    for a, b in bins:
        hits = 0
        for _ in range(N):
            r = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            hits += base.trial(rng, P, np.array([r*np.cos(th), r*np.sin(th)]), car_model=Car(P))
        row.append(hits/N)
    print(f'{name:<34}', '  '.join(f'{x:7.0%}' for x in row), flush=True)
