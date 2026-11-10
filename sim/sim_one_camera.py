# 2026-11-04: one camera instead of two, including HTX Studio's layout (one wide-angle camera on
# the rim looking straight up). With one camera the distance has to come from gravity (the fit
# needs the parabola's curvature) or from the ball's apparent size. Same mecanum car (242 rpm,
# mu 0.5) and planner as sim_wheel_traction.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
base = sp.base

# camera orientation: columns = image right, image down, optical axis (world: x toward thrower, z up)
tilt = np.radians(45)
FWD = np.c_[[0, -1, 0], np.cross([np.cos(tilt), 0, np.sin(tilt)], [0, -1, 0]), [np.cos(tilt), 0, np.sin(tilt)]]
UP = np.eye(3)                     # image right = toward the thrower, optical axis = up
FISH160 = dict(fisheye=True, f=160/np.radians(80))          # 160 deg across 320 px (120 deg across 240)
CFG = {
 '2 台朝丟的人（目前）': dict(),
 '1 台朝丟的人': dict(cam_list=[((0.0, 0, 0.05), FWD)]),
 '1 台朝上，原廠鏡頭 66°': dict(cam_list=[((0.17, 0, 0.0), UP)]),
 '1 台朝上，160° 魚眼': dict(cam_list=[((0.17, 0, 0.0), UP)], **FISH160),
 '1 台朝上，160° 魚眼＋球的大小': dict(cam_list=[((0.17, 0, 0.0), UP)], size_px=1.0, **FISH160),
 '同上，丟的東西大小差 ±10%': dict(cam_list=[((0.17, 0, 0.0), UP)], size_px=1.0, size_err=0.1, **FISH160),
 # HTX-like: 2 MP, 150 deg fisheye, detector on a small computer (~40 ms), 30 fps
 '1 台朝上，200 萬畫素＋球的大小': dict(cam_list=[((0.17, 0, 0.0), UP)], fisheye=True, W=1920, H=1080,
                                    f=960/np.radians(75), spx=1.5, size_px=2.0, fps=30, proc=0.04),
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
            off = np.array([rr*np.cos(th), rr*np.sin(th)])
            hits += base.trial(rng, P, off, car_model=wt.CarPW(P))
        row.append(hits/N)
    return f'{name:<30}' + '  '.join(f'{x:7.0%}' for x in row)

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    extra = sys.argv[2:]           # e.g. min_obs=10, applied to every setting
    ch_all = {k: float(v) if '.' in v else int(v) for k, v in (e.split('=') for e in extra)}
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins), ch_all or '')
    with Pool(len(CFG)) as pool:
        for line in pool.imap(run, [(k, {**v, **ch_all}, N) for k, v in CFG.items()]):
            print(line, flush=True)
