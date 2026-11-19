# 2026-11-09: would a larger frame help? On the OV3660, 320x240 RGB565/YUV422 tops out at 14.8 fps
# and JPEG needs 52 ms to decode (notes/experiments/E02). Compare the current 240x176 at 29.6 fps with 320x240
# at the measured rate, with JPEG decoding (about 19 fps, +52 ms), and at a hypothetical 29.6 fps.
# Same design and throws as sim_ov3660; the focal length scales with the width.
import sys
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_ov3660 as so
O = so.OV3660
F320 = 131.5 * 320 / 240
CFG = {
 '240×176、29.6 fps（現行）': O,
 '320×240、14.8 fps（實測）': {**O, 'f': F320, 'W': 320, 'H': 240, 'fps': 14.8},
 '320×240 JPEG 解碼、19 fps、+52 ms': {**O, 'f': F320, 'W': 320, 'H': 240, 'fps': 19, 'proc': 0.060},
 '320×240、假設 29.6 fps': {**O, 'f': F320, 'W': 320, 'H': 240},
}
if __name__ == '__main__':
    with Pool(4) as p:
        for line in p.imap(so.run, [(k, v, 600) for k, v in CFG.items()]): print(line, flush=True)
