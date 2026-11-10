# 2026-11-04: is a faster motor than 399 rpm better? XYT JGA25-370 1285 winding at 12 V, scaled
# from the vendor table (1:21.3 = 399 rpm / 2.4 kg*cm, 1:35 = 242 rpm / 3.9 kg*cm): no-load
# speed ~ 8,500/G rpm, stall torque ~ 0.112*G kg*cm, stall current 1.5 A. Ratios 14, 17 and 27
# are not on the usual JGA25-370 list; they only show the trend. Same throws as sim_upgrades.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
base = sp.base

RATIOS = [9.6, 14, 17, 21.3, 27, 35]
STD = {9.6, 21.3, 35}

def run(item):
    G, N = item
    sp.motor = wt.mk(0.112*G, 8500/G, 1.5)
    P = {**sp.BASE, 'G': G, 'f': 246, 'mu': 0.5}; row = []
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            hits += base.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]), car_model=wt.CarPW(P))
        row.append(hits/N)
    # wheel torque that just reaches the traction limit going forward (mecanum: per wheel
    # sqrt2*eta*tau/r = mu*m*g/4), and the current that takes
    tau = P['mu']*P['mass']*sp.g*P['r']/(4*np.sqrt(2)*P['eta'])/0.0981
    frac = tau/(0.112*G)
    cur = f'{min(frac, 1)*1.5:.1f} A' + ('（扭力不夠）' if frac > 1 else '')
    name = f'1:{G}（{8500/G:.0f} rpm、{0.112*G:.1f} kg·cm）' + ('' if G in STD else '＊')
    return f'{name:<28}' + '  '.join(f'{x:7.0%}' for x in row) + f'   起步電流 {cur}'

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins), '  （＊不是常見的減速比）')
    with Pool(len(RATIOS)) as pool:
        for line in pool.imap(run, [(G, N) for G in RATIOS]):
            print(line, flush=True)
