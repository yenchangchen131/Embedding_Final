# Monte Carlo: monocular camera on bin rim, estimate landing point from bearings + known g.
import numpy as np
rng = np.random.default_rng(0)
g = 9.8
def run(fov_deg=90, width=320, tilt_deg=45, fps=25, sigma_px=0.5, ball=0.07, N=2000):
    f = (width/2)/np.tan(np.radians(fov_deg/2))
    res = {}
    for cut in [0.15, 0.25, 0.35, 0.45, 0.55]:
        errs = []
        for _ in range(N):
            # true landing offset relative to bin (forward dx, lateral dy)
            dx, dy = rng.uniform(-0.5, 0.5, 2)
            D = 2.0 + rng.uniform(-0.3, 0.3)       # thrower distance
            z0 = 0.6 + rng.uniform(-0.1, 0.1)      # release height above rim
            apex = 1.1 + rng.uniform(-0.3, 0.3)
            vz = np.sqrt(2*g*(apex - z0)) if apex > z0 else 1.0
            T = (vz + np.sqrt(vz**2 + 2*g*z0))/g
            # forward axis d: from D at t=0 to dx at T; lateral from y0 to dy
            y0 = rng.uniform(-0.2, 0.2)
            v = (D - dx)/T; vy = (dy - y0)/T
            t = np.arange(0.04, cut + 1e-9, 1/fps)
            d = D - v*t; y = y0 + vy*t; z = z0 + vz*t - 0.5*g*t**2
            # camera: optical axis tilted up by tilt; project, add pixel noise, back to bearings
            c, s = np.cos(np.radians(tilt_deg)), np.sin(np.radians(tilt_deg))
            Xc = y; Yc = -( -s*d + c*z); Zc = c*d + s*z   # x right, y down, z forward
            ok = Zc > 0
            u = f*Xc/Zc + rng.normal(0, sigma_px, t.size)
            w = f*Yc/Zc + rng.normal(0, sigma_px, t.size)
            # also require ball size >= 2 px and in image
            size = f*ball/np.sqrt(d**2+y**2+z**2)
            ok &= (np.abs(u) < width/2) & (np.abs(w) < width*3/8) & (size >= 2)
            if ok.sum() < 4: errs.append(np.nan); continue
            t2, u2, w2 = t[ok], u[ok], w[ok]
            # back to ray in world (d forward, y lateral, z up)
            rx, ry, rz = u2/f, -w2/f, np.ones_like(u2)   # camera frame: right, up(-down), forward
            Dd = c*rz - s*ry; Zz = s*rz + c*ry; Yy = rx
            tth, tph = Zz/Dd, Yy/Dd
            # tanθ(d0 - v t) = z0 + vz t - g t^2/2  -> linear in (d0,v,z0,vz)
            A = np.c_[tth, -tth*t2, -np.ones_like(t2), -t2]; b = -0.5*g*t2**2
            p, *_ = np.linalg.lstsq(A, b, rcond=None)
            d0e, ve, z0e, vze = p
            # lateral: tanφ (d0 - v t) = y0 + vy t
            dd = d0e - ve*t2
            B = np.c_[np.ones_like(t2), t2]; q, *_ = np.linalg.lstsq(B, tph*dd, rcond=None)
            disc = vze**2 + 2*g*z0e
            if disc < 0: errs.append(np.nan); continue
            Te = (vze + np.sqrt(disc))/g
            ex = (d0e - ve*Te) - dx; ey = (q[0] + q[1]*Te) - dy
            errs.append(np.hypot(ex, ey) if True else 0)
            res.setdefault(('x', cut), []).append(abs(ex)); res.setdefault(('y', cut), []).append(abs(ey))
        e = np.array(errs)
        res[cut] = e
    return res
for cfg in [dict(sigma_px=0.0), dict(sigma_px=0.1), dict(), dict(sigma_px=1.0)]:
    r = run(**cfg)
    print(cfg or 'QVGA 90deg sigma0.5')
    for cut in [0.15, 0.25, 0.35, 0.45, 0.55]:
        x = np.array(r[('x',cut)]) if ('x',cut) in r else np.array([np.nan]); y = np.array(r[('y',cut)]) if ('y',cut) in r else np.array([np.nan])
        valid = np.mean(~np.isnan(r[cut]))
        print(f"  t={cut:.2f}s 前後誤差 中位 {np.nanmedian(x)*100:5.1f}cm 90% {np.nanpercentile(x,90)*100:6.1f}cm | 左右 中位 {np.nanmedian(y)*100:4.1f}cm 90% {np.nanpercentile(y,90)*100:5.1f}cm | 可算比例 {valid:.2f}")
