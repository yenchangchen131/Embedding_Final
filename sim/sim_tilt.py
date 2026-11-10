# 2026-11-04: how far up should the cameras tilt? 45 deg was picked when the lens was assumed to be
# 90 deg wide; the XIAO OV2640 is ~66 deg across and ~52 deg top to bottom (f ~246 px at 320x240).
# Same throws as sim_upgrades; also the median time of the first estimate.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
base = sp.base

TILTS = [30, 35, 40, 45, 50, 55, 60]

def run(item):
    tilt, N = item
    sp.motor = wt.M242
    P = {**sp.BASE, 'G': 35, 'f': 246, 'mu': 0.5, 'tilt': tilt}; row = []; first = []
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi); log = {}
            hits += base.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]), car_model=wt.CarPW(P), log=log)
            if log['est']: first.append(log['est'][0]['t'])
        row.append(hits/N)
    lo, hi = tilt - np.degrees(np.arctan(120/246)), tilt + np.degrees(np.arctan(120/246))
    return (f'往上 {tilt}°（看得到仰角 {lo:.0f}～{hi:.0f}°）'.ljust(26) + '  '.join(f'{x:7.0%}' for x in row)
            + f'   第一次預測 {np.median(first):.2f} s')

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(TILTS)) as pool:
        for line in pool.imap(run, [(t, N) for t in TILTS]):
            print(line, flush=True)
