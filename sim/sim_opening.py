# 2026-11-16: Catch rate vs opening size and shape from the miss vectors of sim_miss_axis (plate cameras).
# Caught if the ball centre is at least one ball radius inside the opening edge.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_miss_axis as ma
ma.N = int(sys.argv[1]); r = 0.043          # Lele ball radius
SHAPES = [('圓 26', 'c', 0.26), ('圓 30', 'c', 0.30), ('圓 35', 'c', 0.35), ('圓 40', 'c', 0.40), ('圓 45（漏斗）', 'c', 0.45),
          ('方 30×30', 'r', (0.30, 0.30)), ('方 35×35', 'r', (0.35, 0.35)),
          ('長方 30 寬×40 長', 'r', (0.40, 0.30)), ('長方 30 寬×45 長', 'r', (0.45, 0.30))]
def ok(m, kind, s):
    if kind == 'c': return np.hypot(m[:, 0], m[:, 1]) <= s/2 - r
    return (np.abs(m[:, 0]) <= s[0]/2 - r) & (np.abs(m[:, 1]) <= s[1]/2 - r)   # s = (x 前後, y 左右)
if __name__ == '__main__':
    with Pool(len(ma.base.bins)) as pool:
        res = pool.map(ma.run, range(len(ma.base.bins)))
    print('桶口 (cm)          ' + '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in ma.base.bins))
    for name, k, s in SHAPES:
        print(f'{name:<18}' + '  '.join(f'{ok(m, k, s).mean():7.0%}' for m in res))
