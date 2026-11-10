# 2026-11-04: per-wheel traction limit for mecanum wheels.
# sim_physics.Car caps the total force at mu*m*g in every direction and divides it by the mass
# including reflected rotor inertia. Here each wheel pushes along K_i/sqrt2 (perpendicular to its
# rollers) and carries a quarter of the weight, so its ground force is capped at mu*m*g/4:
# forward/sideways cap 0.71*mu*m*g, diagonal 0.5*mu*m*g. Wheels that hit the cap slip, so their
# rotor inertia no longer loads the chassis. Camera: XIAO OV2640 ~66 deg horizontal (f ~246 px).
import sys, numpy as np
sys.path.insert(0, '.')
import sim_physics as sp
base, g = sp.base, sp.g
K = np.array([[1, -1], [1, 1], [1, 1], [1, -1]], dtype=float)

class CarPW(sp.Car):
    def step(s, vdes, dt):
        P, m, r = s.P, s.m, s.P['r']
        w = K @ s.v / r; wd = K @ vdes / r
        vb = P['vbat']
        duty = np.clip(wd/(m['w0']*vb/12) + P['kp']*(wd - w), -1, 1)
        for _ in range(2):
            frac = duty*vb/12 - w/m['w0']
            tau = m['tau_s']*frac; cur = m['i_s']*frac
            cur = np.clip(cur, -P['ilim'], P['ilim']); tau = m['tau_s']*cur/m['i_s']
            vb = P['vbat'] - P['rint']*np.abs(cur).sum()
        Jw = m['J'] + 0.5*P['m_wheel']*r*r            # rotor (through gearbox) + wheel, at the wheel
        cap = P['mu']*P['mass']*g/4
        slip = np.zeros(4, bool); gcap = np.zeros(4)
        for _ in range(4):                             # find which wheels slip
            M = P['mass']*np.eye(2); rhs = np.zeros(2)
            for i in range(4):
                if slip[i]: rhs += gcap[i]*K[i]/np.sqrt(2)
                else: M += (Jw/r**2)*np.outer(K[i], K[i]); rhs += P['eta']*tau[i]/r*K[i]
            a = np.linalg.solve(M, rhs)
            gi = np.sqrt(2)*(P['eta']*tau - Jw*(K @ a)/r)/r   # ground force along K_i/sqrt2
            new = slip | (np.abs(gi) > cap)
            gcap = np.where(new & ~slip, np.sign(gi)*cap, gcap)
            if (new == slip).all(): break
            slip = new
        spd = np.linalg.norm(s.v)
        if spd > 1e-3: a -= P['crr']*g*s.v/spd
        s.v = s.v + a*dt; s.pos = s.pos + s.v*dt

def mk(tau_kgcm, rpm, i_s):
    return lambda G: dict(tau_s=tau_kgcm*0.0981, w0=rpm*2*np.pi/60, i_s=i_s, J=2e-7*G*G)
M242, M399, M280 = mk(3.9, 242, 1.5), mk(2.4, 399, 1.5), mk(1.7, 280, 1.3)
CFG = {
 '242 轉、μ0.5': (M242, 35, dict(mu=0.5)),
 '399 轉、μ0.5': (M399, 21.3, dict(mu=0.5)),
 '280 轉（1260 款）、μ0.5': (M280, 21.3, dict(mu=0.5)),
 '242 轉、μ0.7（抓地好）': (M242, 35, dict(mu=0.7)),
 '280 轉（1260 款）、μ0.7': (M280, 21.3, dict(mu=0.7)),
 '242 轉、μ0.3（塑膠滾子）': (M242, 35, dict(mu=0.3)),
 '242 轉、μ0.5、規劃加速度 1.8': (M242, 35, dict(mu=0.5, acc=1.8)),
}
if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 200
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    for name, (mot, G, ch) in CFG.items():
        sp.motor = mot
        P = dict(sp.BASE, G=G, f=246, **ch); rng = np.random.default_rng(1); row = []
        for a, b in base.bins:
            hits = 0
            for _ in range(N):
                rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
                off = np.array([rr*np.cos(th), rr*np.sin(th)])
                hits += base.trial(rng, P, off, car_model=CarPW(P))
            row.append(hits/N)
        print(f'{name:<30}', '  '.join(f'{x:7.0%}' for x in row), flush=True)
