# 2026-11-04: light paper balls feel air drag; how wrong is the no-drag parabola prediction?
# Drag acceleration = -k|v|v, k = rho*Cd*A/(2m). Thrown straight at the bin from 2 m, release
# 0.6 m above the rim, apex 1.1 m above the rim, landing at the bin centre. Positions are exact
# (no camera noise) at 50 Hz from 0.04 s; fit up to time tc, predict where it reaches rim height.
# A model with drag (k measured beforehand) is also fitted, with k off by +-30%.
# Rough first look: every point weighs the same and nothing is re-planned, so this overstates
# the effect. The end-to-end catch rate with drag is in sim_ball.py.
import numpy as np
g, rho = 9.8, 1.2

def acc(v, k):
    return np.array([0.0, -g]) - k*np.linalg.norm(v)*v

def fly(p, v, k, t_end=None, dt=0.002):
    # RK4 in the vertical plane (x toward the bin, z up); returns times and positions until z < 0
    ts, ps = [0.0], [p.copy()]; t = 0.0
    while (t_end is None and (p[1] >= 0 or t < 0.05)) or (t_end is not None and t < t_end - 1e-12):
        k1v = acc(v, k); k1p = v
        k2v = acc(v + dt/2*k1v, k); k2p = v + dt/2*k1v
        k3v = acc(v + dt/2*k2v, k); k3p = v + dt/2*k2v
        k4v = acc(v + dt*k3v, k); k4p = v + dt*k3v
        p = p + dt/6*(k1p + 2*k2p + 2*k3p + k4p); v = v + dt/6*(k1v + 2*k2v + 2*k3v + k4v)
        t += dt; ts.append(t); ps.append(p.copy())
        if t > 3: break
    return np.array(ts), np.array(ps)

def landing(p, v, k):
    ts, ps = fly(p, v, k)
    i = np.argmax((ps[:, 1] < 0) & (ts > 0.05))
    f = ps[i-1, 1]/(ps[i-1, 1] - ps[i, 1])
    return ps[i-1, 0] + f*(ps[i, 0] - ps[i-1, 0]), ts[i-1] + f*(ts[i] - ts[i-1])

def aim(k, D=2.0, z0=0.6, apex=1.1):
    # initial velocity (toward the bin, up) that peaks at apex and lands at the bin centre
    p0 = np.array([0.0, z0]); u = np.array([2.5, 3.1])
    for _ in range(30):
        def res(u):
            ts, ps = fly(p0, u, k)
            return np.array([landing(p0, u, k)[0] - D, ps[:, 1].max() - apex])
        r = res(u)
        if np.abs(r).max() < 1e-4: break
        J = np.c_[(res(u + [1e-4, 0]) - r)/1e-4, (res(u + [0, 1e-4]) - r)/1e-4]
        u = u - np.linalg.solve(J, r)
    return p0, u

def predict_parabola(t, P):
    # z = z0 + vz t - g t^2/2, x = x0 + vx t
    A = np.c_[np.ones_like(t), t]
    (x0, vx), *_ = np.linalg.lstsq(A, P[:, 0], rcond=None)
    (z0, vz), *_ = np.linalg.lstsq(A, P[:, 1] + 0.5*g*t*t, rcond=None)
    T = (vz + np.sqrt(vz*vz + 2*g*z0))/g
    return x0 + vx*T

def predict_drag(t, P, k):
    # Gauss-Newton on (x0, z0, vx, vz) with the drag model
    q = np.r_[P[0], (P[-1] - P[0])/(t[-1] - t[0])]
    def model(q):
        ts, ps = fly(q[:2], q[2:], k, t_end=t[-1])
        return np.c_[np.interp(t, ts, ps[:, 0]), np.interp(t, ts, ps[:, 1])].ravel()
    for _ in range(8):
        r = model(q) - P.ravel()
        J = np.c_[[(model(q + e*1e-5) - model(q))/1e-5 for e in np.eye(4)]].T
        q = q - np.linalg.lstsq(J, r, rcond=None)[0]
    return landing(q[:2], q[2:], k)[0]

OBJ = {  # mass (kg), diameter (m), drag coefficient
 '衛生紙團（3 g、6 cm）': (0.003, 0.06, 0.7),
 '揉緊的影印紙（5 g、6 cm）': (0.005, 0.06, 0.7),
 '海綿球（10 g、7 cm）': (0.010, 0.07, 0.5),
 'EVA 海綿棒球（17 g、6.2 cm）': (0.017, 0.062, 0.5),
 '樂樂棒球（PU、70 g、8.6 cm）': (0.070, 0.086, 0.5),
 '彩色紙包黏土（30 g、6 cm）': (0.030, 0.06, 0.7),
 '沙包（60 g、7 cm）': (0.060, 0.07, 0.8),
 '網球（58 g、6.7 cm）': (0.058, 0.067, 0.55),
}
if __name__ == '__main__':
    tcs = [0.2, 0.3, 0.4, 0.5]
    print('預測誤差（cm）', '  '.join(f'{tc:.1f} s' for tc in tcs), '  （拋物線模型｜加空氣阻力、k 差 ±30%）')
    for name, (m, d, cd) in OBJ.items():
        k = rho*cd*np.pi*(d/2)**2/(2*m)
        p0, u = aim(k); xl, T = landing(p0, u, k)
        ts, ps = fly(p0, u, k)
        e1, e2 = [], []
        for tc in tcs:
            sel = (ts >= 0.04) & (ts <= tc + 1e-9) & (np.round(ts/0.002) % 10 == 0)   # 50 Hz
            t, P = ts[sel], ps[sel]
            e1.append(abs(predict_parabola(t, P) - xl)*100)
            e2.append(max(abs(predict_drag(t, P, k*s) - xl) for s in (0.7, 1.3))*100)
        print(f'{name:<20} 阻力 {k*np.linalg.norm(u)**2:4.1f} m/s²（出手）、落地 {T:.2f} s：',
              '  '.join(f'{x:5.0f}' for x in e1), ' | ', '  '.join(f'{x:4.0f}' for x in e2))
