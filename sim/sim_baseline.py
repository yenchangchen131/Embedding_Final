# 2026-11-16: camera spacing on the base plate. The seats must stay on the 300 mm plate (the
# wheels sit right outside it), so the lenses can be at most about 260 mm apart.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_plate_cam as pc
def cfg(B):
    return {'tilt': 40, 'cam_list': [(np.array([0.135, s*B/2, -0.30]), None) for s in (1, -1)]}
CFG = {f'底板、比桶口低 30 cm、相距 {B*100:.0f} cm': cfg(B) for B in (0.30, 0.26, 0.24)}
if __name__ == '__main__':
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in pc.base.bins))
    with Pool(len(CFG)) as pool:
        for line in pool.imap(pc.run, [(k, v, 600) for k, v in CFG.items()]):
            print(line, flush=True)
