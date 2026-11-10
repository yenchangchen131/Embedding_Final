# Two cameras on the bin (stereo, baseline B): 3D points with range-dependent noise, fit 3D parabola.
import numpy as np
rng = np.random.default_rng(0); g = 9.8
def run(B, f=160, spx=0.7):
    print(f"桶上雙攝影機 基線 {B*100:.0f} cm, f={f}px, 雜訊 {spx}px")
    for cut in [0.25, 0.35, 0.45]:
        ex, ey = [], []
        for _ in range(2000):
            dx, dy = rng.uniform(-0.5, 0.5, 2)
            D = 2.0 + rng.uniform(-0.3, 0.3); z0 = 0.6 + rng.uniform(-0.1, 0.1); apex = 1.1 + rng.uniform(-0.3, 0.3)
            vz = np.sqrt(2*g*(apex - z0)); T = (vz + np.sqrt(vz**2 + 2*g*z0))/g
            y0 = rng.uniform(-0.2, 0.2); v = (D - dx)/T; vy = (dy - y0)/T
            t = np.arange(0.04, cut + 1e-9, 1/25)
            d = D - v*t; y = y0 + vy*t; z = z0 + vz*t - 0.5*g*t**2
            R = np.sqrt(d**2 + y**2 + z**2)
            sr = R**2/(f*B)*spx; sa = R/f*spx     # range noise, cross-range noise
            u = np.c_[d, y, z]/R[:, None]
            # perturb along ray and two perpendicular directions (approx: perpendicular noise isotropic)
            P = np.c_[d, y, z] + u*rng.normal(0, 1, t.size)[:, None]*sr[:, None] + rng.normal(0, 1, (t.size, 3))*sa[:, None]
            A = np.c_[np.ones_like(t), t]
            cd, *_ = np.linalg.lstsq(A, P[:, 0], rcond=None); cy, *_ = np.linalg.lstsq(A, P[:, 1], rcond=None)
            cz, *_ = np.linalg.lstsq(A, P[:, 2] + 0.5*g*t**2, rcond=None)
            Te = (cz[1] + np.sqrt(max(cz[1]**2 + 2*g*cz[0], 0)))/g
            ex.append(abs(cd[0] + cd[1]*Te - dx)); ey.append(abs(cy[0] + cy[1]*Te - dy))
        ex, ey = np.array(ex), np.array(ey)
        print(f"  t={cut:.2f}s 前後 中位 {np.median(ex)*100:.1f}cm 90% {np.percentile(ex,90)*100:.1f}cm | 左右 中位 {np.median(ey)*100:.1f}cm 90% {np.percentile(ey,90)*100:.1f}cm")
for B in [0.15, 0.30]: run(B)
