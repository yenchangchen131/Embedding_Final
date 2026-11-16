# 2026-11-16: Cameras on the base plate instead of the rim: front edge (x=+0.15), 30 cm apart,
# z = camera height relative to the rim. Same throws and settings as sim_ov3660.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp, sim_wheel_traction as wt, sim_ball as sb, sim_ov3660 as ov
base = sp.base

def plate(z, tilt=40):
    return {'tilt': tilt, 'cam_list': [(np.array([0.15, s*0.15, z]), None) for s in (1, -1)]}

CFG = {'桶口（現行）': {}}
for z in (-0.37, -0.27, -0.22):
    for t in (40, 50, 60):
        CFG[f'底板、鏡頭比桶口低 {-z*100:.0f} cm、{t}°'] = plate(z, t)

def run(item):
    name, ch, N = item
    P = {**sp.BASE, 'mu': 0.5, **ov.DESIGN, **ov.OV3660, **ch}
    if 'cam_list' in P:
        t = np.radians(P['tilt'])
        fwd = np.array([np.cos(t), 0, np.sin(t)]); right = np.array([0, -1, 0])
        Rc = np.c_[right, np.cross(fwd, right), fwd]
        P['cam_list'] = [(p, Rc) for p, _ in P['cam_list']]
    sp.motor = getattr(wt, P['motor']); row = []
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            hits += base.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]), car_model=wt.CarPW(P))
        row.append(hits/N)
    return f'{name:<28}' + '  '.join(f'{x:6.0%}' for x in row)

if __name__ == '__main__':
    N = int(sys.argv[1])
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(CFG)) as pool:
        for line in pool.imap(run, [(k, v, N) for k, v in CFG.items()]):
            print(line, flush=True)
