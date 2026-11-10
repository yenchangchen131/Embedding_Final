# Side camera baseline: measures (x, z) in throw plane with noise sigma (m), 25 fps.
import numpy as np
rng = np.random.default_rng(0); g = 9.8
for sigma in [0.01, 0.02]:
    print(f"側面攝影機 每點雜訊 {sigma*100:.0f} cm")
    for cut in [0.15, 0.25, 0.35]:
        e = []
        for _ in range(2000):
            D = 2.0 + rng.uniform(-0.3, 0.3); z0 = 0.6 + rng.uniform(-0.1, 0.1); apex = 1.1 + rng.uniform(-0.3, 0.3)
            vz = np.sqrt(2*g*(apex - z0)); T = (vz + np.sqrt(vz**2 + 2*g*z0))/g; vx = D/T
            t = np.arange(0.04, cut + 1e-9, 1/25)
            x = vx*t + rng.normal(0, sigma, t.size); z = z0 + vz*t - 0.5*g*t**2 + rng.normal(0, sigma, t.size)
            px = np.polyfit(t, x, 1)
            q, *_ = np.linalg.lstsq(np.c_[np.ones_like(t), t], z + 0.5*g*t**2, rcond=None)
            Te = (q[1] + np.sqrt(q[1]**2 + 2*g*q[0]))/g
            e.append(abs(np.polyval(px, Te) - D))
        e = np.array(e); print(f"  t={cut:.2f}s 前後誤差 中位 {np.median(e)*100:.1f}cm 90% {np.percentile(e,90)*100:.1f}cm")
