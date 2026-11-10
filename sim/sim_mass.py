# 2026-11-04: how much does car weight matter? 5 mm basswood plywood base ~225 g; the same plate
# in acrylic (1.19 g/cm3, about 2.4 times denser) ~535 g, so the car gets ~0.3 kg heavier.
# Same throws as sim_upgrades.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
base = sp.base

CFG = {
 '2.0 kg（合板挖洞、輕的桶子）': dict(mass=2.0),
 '2.2 kg（目前的假設）': dict(mass=2.2),
 '2.5 kg（5 mm 壓克力底板）': dict(mass=2.5),
}

def run(item):
    name, ch, N = item
    sp.motor = wt.M242
    P = {**sp.BASE, 'G': 35, 'f': 246, 'mu': 0.5, **ch}; row = []
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            hits += base.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]), car_model=wt.CarPW(P))
        row.append(hits/N)
    return f'{name:<24}' + '  '.join(f'{x:7.0%}' for x in row)

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(CFG)) as pool:
        for line in pool.imap(run, [(k, v, N) for k, v in CFG.items()]):
            print(line, flush=True)
