# 2026-11-04: is "12 V 400 rpm" enough to go on? The same speed can come with very different torque:
# the XYT 1285 winding at 1:21.3 is 399 rpm / 2.4 kg*cm; the weaker 1260 winding would need about
# 1:14 for that speed and gives ~1.1 kg*cm. No-load speed stays at 400 rpm and only the stall torque
# changes (stall current 1.5 A, 1:21.3 rotor inertia). Same throws as sim_upgrades.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
base = sp.base

TORQUES = [2.4, 2.0, 1.7, 1.4, 1.1]

def run(item):
    tq, N = item
    sp.motor = wt.mk(tq, 400, 1.5)
    P = {**sp.BASE, 'G': 21.3, 'f': 246, 'mu': 0.5}; row = []
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            hits += base.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]), car_model=wt.CarPW(P))
        row.append(hits/N)
    # wheel torque that just reaches the traction limit going forward, as in sim_rpm
    frac = P['mu']*P['mass']*sp.g*P['r']/(4*np.sqrt(2)*P['eta'])/0.0981/tq
    note = f'起步要用到堵轉扭力的 {min(frac, 1):.0%}' + ('（扭力不夠）' if frac > 1 else '')
    return f'400 rpm、{tq:.1f} kg·cm'.ljust(22) + '  '.join(f'{x:7.0%}' for x in row) + '   ' + note

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('空載 400 rpm，只改堵轉扭力；落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(TORQUES)) as pool:
        for line in pool.imap(run, [(t, N) for t in TORQUES]):
            print(line, flush=True)
