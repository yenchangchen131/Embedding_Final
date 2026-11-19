# 2026-11-09: the XIAO arrived with an OV3660, not the OV2640 the design assumed. Measured on the
# board (notes/experiments/E02, E03): RGB565 240x176 at 29.6 fps, focal length 131.5 px (about 85 x 68 deg).
# Compare with the OV2640 assumption (320x240, f 246 px, 25 fps) on the current design: Lele ball,
# 399 rpm, 45 cm funnel, start after 4 frames, cameras tilted up 40 deg. Then sweep the tilt and
# split the change into frame rate and lens. Same throws as sim_upgrades.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
import sim_ball as sb
base = sp.base

DESIGN = {**sb.ball(0.070, 0.086, 0.5, opening=0.45), 'motor': 'M399', 'G': 21.3, 'mass': 2.3,
          'min_obs': 4, 'tilt': 40}
OV2640 = dict(f=246, W=320, H=240, fps=25)
OV3660 = dict(f=131.5, W=240, H=176, fps=29.6)
CFG = {
 'OV2640 假設（320×240、25 fps）': OV2640,
 'OV3660 實測（240×176、29.6 fps）': OV3660,
 'OV3660 鏡頭、25 fps': {**OV3660, 'fps': 25},
 'OV2640 鏡頭、29.6 fps': {**OV2640, 'fps': 29.6},
 **{f'OV3660 實測、往上 {t}°': {**OV3660, 'tilt': t} for t in (30, 35, 45, 50)},
}

def run(item):
    name, ch, N = item
    P = {**sp.BASE, 'mu': 0.5, **DESIGN, **ch}; row = []; first = []
    sp.motor = getattr(wt, P['motor'])
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi); log = {}
            hits += base.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]), car_model=wt.CarPW(P), log=log)
            if log['est']: first.append(log['est'][0]['t'])
        row.append(hits/N)
    half = np.degrees(np.arctan(P['H']/2/P['f']))
    return (f'{name:<30}' + '  '.join(f'{x:7.0%}' for x in row)
            + f'   仰角 {P["tilt"] - half:.0f}～{P["tilt"] + half:.0f}°，第一次預測 {np.median(first):.2f} s')

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(CFG)) as pool:
        for line in pool.imap(run, [(k, v, N) for k, v in CFG.items()]):
            print(line, flush=True)
