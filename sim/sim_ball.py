# 2026-11-04: catch rate for the things we might throw. Air drag -k|v|v bends the real path,
# k = rho*Cd*A/(2m); the estimator still fits a parabola. A bigger ball also leaves less room in
# the opening (catch if the ball centre is within opening radius - ball radius). Same throws as
# sim_upgrades.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
base = sp.base

def ball(m, d, cd, opening=0.35):
    return dict(drag_k=1.2*cd*np.pi*(d/2)**2/(2*m), accept=opening/2 - d/2)
LELE = ball(0.070, 0.086, 0.5)          # 樂樂棒球用球：橘黃色 PU 發泡、約 70 g、圓周 27 cm
CFG = {
 '7 cm、沒有空氣阻力（之前的假設）': dict(),
 '樂樂棒球（PU、70 g、8.6 cm）': LELE,
 'EVA 海綿棒球（17 g、6.2 cm）': ball(0.017, 0.062, 0.5),
 '揉緊的影印紙（5 g、6 cm）': ball(0.005, 0.06, 0.7),
 '衛生紙團（3 g、6 cm）': ball(0.003, 0.06, 0.7),
 '樂樂棒球＋399 轉＋漏斗': {**ball(0.070, 0.086, 0.5, opening=0.45), 'motor': 'M399', 'G': 21.3, 'mass': 2.3},
}

def run(item):
    name, ch, N = item
    P = {**sp.BASE, 'G': 35, 'f': 246, 'mu': 0.5, **ch}; row = []
    sp.motor = getattr(wt, P.get('motor', 'M242'))
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            hits += base.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]), car_model=wt.CarPW(P))
        row.append(hits/N)
    return f'{name:<28}' + '  '.join(f'{x:7.0%}' for x in row)

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(CFG)) as pool:
        for line in pool.imap(run, [(k, v, N) for k, v in CFG.items()]):
            print(line, flush=True)
