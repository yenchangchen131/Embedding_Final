# 2026-11-04: the ways to catch farther, side by side on the same throws (same seeds as
# sim_swerve, so shared settings give identical numbers): faster car (399 rpm, swerve), less
# travel (funnel, opening 45 cm), earlier prediction (start after 4 frames, higher frame rate),
# 4S battery, and combinations.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
import sim_swerve as sw
base = sp.base

M399 = dict(motor='M399', G=21.3)
FUNNEL = dict(accept=0.19, mass=2.3)
CFG = {
 '目前': ('mec', dict()),
 '399 轉': ('mec', M399),
 '漏斗（開口 45 cm）': ('mec', FUNNEL),
 '拍到 4 張就出發': ('mec', dict(min_obs=4)),
 '30 fps': ('mec', dict(fps=30)),
 '60 fps（OV5640）': ('mec', dict(fps=60)),
 '4S 電池（14.8 V）': ('mec', dict(vbat=14.8)),
 '舵輪 4 組，270° 舵機': ('sw', sw.SW),
 '399 轉＋漏斗': ('mec', {**M399, **FUNNEL}),
 '399 轉＋漏斗＋60 fps': ('mec', {**M399, **FUNNEL, 'fps': 60}),
}

def run(item):
    name, (kind, ch), N = item
    P = {**sp.BASE, 'G': 35, 'f': 246, 'mu': 0.5, **ch}; row = []
    sp.motor = getattr(wt, P.get('motor', 'M242'))
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            off = np.array([rr*np.cos(th), rr*np.sin(th)])
            hits += base.trial(rng, P, off, car_model=wt.CarPW(P) if kind == 'mec' else sw.Swerve(P))
        row.append(hits/N)
    return f'{name:<24}' + '  '.join(f'{x:7.0%}' for x in row)

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(CFG)) as pool:
        for line in pool.imap(run, [(k, v, N) for k, v in CFG.items()]):
            print(line, flush=True)
