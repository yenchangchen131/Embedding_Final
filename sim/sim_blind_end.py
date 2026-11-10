# 2026-11-10: on the XIAO the falling ball fades out of the color threshold (motion blur) in the
# last 3-5 frames before landing. How much does losing the end of the flight cost? Same design
# and throws as sim_ov3660 (OV3660 measured, 29.6 fps, tilt 40 deg); no frames are taken in the
# last blind_last seconds of the flight. Also reports how early the frames already stop without
# it (the ball leaves the view near the bin).
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
from sim_ov3660 import DESIGN, OV3660
base = sp.base

CFG = {f'最後 {b:.2f} s 沒有影格': {**OV3660, 'blind_last': b} for b in (0, 0.10, 0.15, 0.20, 0.30)}

def run(item):
    name, ch, N = item
    P = {**sp.BASE, 'mu': 0.5, **DESIGN, **ch}; row = []; gap = []
    sp.motor = getattr(wt, P['motor'])
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi); log = {}
            hits += base.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]), car_model=wt.CarPW(P), log=log)
            if log['obs']: gap.append(log['T'] - max(o['tf'] for o in log['obs']))
        row.append(hits/N)
    return (f'{name:<20}' + '  '.join(f'{x:7.0%}' for x in row)
            + f'   最後一張影格離落地 {np.median(gap):.2f} s（中位數）')

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(CFG)) as pool:
        for line in pool.imap(run, [(k, v, N) for k, v in CFG.items()]):
            print(line, flush=True)
