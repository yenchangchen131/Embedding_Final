# 2026-11-16: Miss vector (ball at rim height - car position) split into x (toward thrower) and y (sideways),
# cameras on the base plate 37 cm below the rim, tilt 40, otherwise sim_ov3660 DESIGN.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp, sim_wheel_traction as wt, sim_ov3660 as ov
base = sp.base

def run(i):
    a, b = base.bins[i]
    P = {**sp.BASE, 'mu': 0.5, **ov.DESIGN, **ov.OV3660, 'tilt': 40}
    t = np.radians(40); fwd = np.array([np.cos(t), 0, np.sin(t)]); right = np.array([0, -1, 0])
    Rc = np.c_[right, np.cross(fwd, right), fwd]
    P['cam_list'] = [(np.array([0.15, s*0.15, -0.37]), Rc) for s in (1, -1)]
    sp.motor = getattr(wt, P['motor']); out = []
    for j in range(N):
        rng = np.random.default_rng(10000*i + j)
        rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi); log = {}
        base.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]), car_model=wt.CarPW(P), log=log)
        out.append(log['ball'](log['T'])[:2] - log['final'])
    return np.array(out)

N = int(sys.argv[1])
if __name__ == '__main__':
    with Pool(len(base.bins)) as pool:
        res = pool.map(run, range(len(base.bins)))
    print('落點距離   |x| 中位數 p90   |y| 中位數 p90  (cm)')
    for (a, b), m in zip(base.bins, res):
        ax, ay = np.abs(m[:, 0])*100, np.abs(m[:, 1])*100
        print(f'{a*100:.0f}-{b*100:.0f}cm   {np.median(ax):5.1f} {np.percentile(ax, 90):5.1f}     {np.median(ay):5.1f} {np.percentile(ay, 90):5.1f}')
