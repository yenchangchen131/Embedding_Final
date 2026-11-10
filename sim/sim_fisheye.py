# 2026-11-04: would a fisheye help? With the ball we will throw (樂樂棒球, 8.6 cm, with drag) and
# the 40 deg tilt from sim_tilt. One camera has to get the distance from the ball's apparent size
# (1 px noise); a 160 deg fisheye on the XIAO (320 px across) sees everything but each pixel covers
# about 2.3 times the angle of the stock lens. Same throws as sim_upgrades.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
import sim_ball as sb
base = sp.base

t = np.radians(40)
fwd = np.array([np.cos(t), 0, np.sin(t)]); right = np.array([0, -1, 0])
FWD40 = np.c_[right, np.cross(fwd, right), fwd]          # columns: image right, image down, axis
UP = np.eye(3)
FISH = dict(fisheye=True, f=160/np.radians(80))
LELE = {**sb.LELE, 'ball_d': 0.086}
CFG = {
 '2 台一般鏡頭、往上 40°（建議）': dict(tilt=40),
 '2 台都換魚眼、往上 40°': dict(tilt=40, **FISH),
 '1 台魚眼朝丟的人、往上 40°': dict(cam_list=[((0.0, 0, 0.05), FWD40)], size_px=1.0, **FISH),
 '1 台魚眼朝上': dict(cam_list=[((0.17, 0, 0.0), UP)], size_px=1.0, **FISH),
}

def run(item):
    name, ch, N = item
    sp.motor = wt.M242
    P = {**sp.BASE, 'G': 35, 'f': 246, 'mu': 0.5, **LELE, **ch}; row = []
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            hits += base.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]), car_model=wt.CarPW(P))
        row.append(hits/N)
    return f'{name:<26}' + '  '.join(f'{x:7.0%}' for x in row)

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('樂樂棒球；落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(CFG)) as pool:
        for line in pool.imap(run, [(k, v, N) for k, v in CFG.items()]):
            print(line, flush=True)
