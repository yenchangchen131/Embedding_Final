# 2026-11-04: swerve drive (舵輪) vs mecanum, same vision loop and planner as sim_wheel_traction.
# Every module turns its wheel toward the commanded velocity (all modules at the same angle,
# pure translation; the drive may run backwards, so a module never turns more than 90 deg),
# with a limited steering rate and, for hobby servos, a 50 Hz command update. While turning,
# each wheel is driven with the component of the command along it (cosine compensation).
# A rubber tyre pushes along the way it points, up to mu*N, so the traction limit is mu*m*g
# in every direction (mecanum: 0.71 forward, 0.5 diagonal). Sideways tyre force stops the
# velocity component across the wheel (or slides at full friction), and the drive gets what
# is left of each wheel's friction circle.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
base, g = sp.base, sp.g

class Swerve:
    def __init__(s, P):
        s.P = P; s.v = np.zeros(2); s.pos = np.zeros(2); s.m = sp.motor(P['G'])
        s.th = s.th_cmd = 0.0; s.k = 0                    # wheels start pointing at the thrower
    def step(s, vdes, dt):
        P, m, r, n = s.P, s.m, s.P['r'], s.P['n_mod']
        hold = int(round(1/(P['servo_hz']*dt))) if P['servo_hz'] else 1
        if s.k % hold == 0 and np.linalg.norm(vdes) > 0.3:  # ~2 cm from target: stop steering
            phi = np.arctan2(vdes[1], vdes[0])
            d = (phi - s.th + np.pi/2) % np.pi - np.pi/2  # shortest turn, mod 180 deg
            tgt = s.th + d
            lim = np.radians(P['servo_range'])/2 if P['servo_range'] else np.inf
            if abs(tgt) > lim + 1e-9:                     # past the servo's end stop:
                # stay at the stop if the miss is small, otherwise swing the long way round
                tgt = np.sign(tgt)*lim if abs(d) < np.radians(P['stop_tol']) else tgt - np.sign(tgt)*np.pi
            s.th_cmd = tgt
        s.k += 1
        s.th += np.clip(s.th_cmd - s.th, -P['steer']*dt, P['steer']*dt)
        u = np.array([np.cos(s.th), np.sin(s.th)]); nv = np.array([-u[1], u[0]])
        vu, vn = s.v @ u, s.v @ nv
        w = vu/r; wd = (vdes @ u)/r
        vb = P['vbat']
        duty = np.clip(wd/(m['w0']*vb/12) + P['kp']*(wd - w), -1, 1)
        for _ in range(2):
            frac = duty*vb/12 - w/m['w0']
            cur = np.clip(m['i_s']*frac, -P['ilim'], P['ilim']); tau = m['tau_s']*cur/m['i_s']
            vb = P['vbat'] - P['rint']*n*abs(cur)
        Jw = m['J'] + 0.5*P['m_wheel']*r*r
        fmax = P['mu']*P['mass']*g/n                      # per wheel, equal load
        fn = -np.sign(vn)*min(fmax, P['mass']/n*abs(vn)/dt)
        cap = np.sqrt(max(fmax**2 - fn**2, 0.0))
        au = n*P['eta']*tau/r/(P['mass'] + n*Jw/r**2)
        gu = P['eta']*tau/r - Jw*au/r**2                  # ground force along the wheel
        if abs(gu) > cap: gu = np.sign(gu)*cap; au = n*gu/P['mass']
        a = au*u + n*fn/P['mass']*nv
        spd = np.linalg.norm(s.v)
        if spd > 1e-3: a -= P['crr']*g*s.v/spd
        s.v = s.v + a*dt; s.pos = s.pos + s.v*dt

# 4 modules: +4 servos and brackets, rubber wheels instead of mecanum. Steering 430 deg/s is a
# 20 kg hobby servo at 6 V (0.14 s/60 deg); 300-600 deg/s all gave the same catch rate.
SW = dict(n_mod=4, mass=2.45, m_wheel=0.05, steer=np.radians(430), servo_hz=50, servo_range=270, stop_tol=20)
CFG = {
 '麥克納姆輪（採用）': ('mec', dict()),
 '舵輪 4 組、270° 舵機': ('sw', SW),
 '舵輪 4 組、180° 舵機（MG996R）': ('sw', dict(SW, servo_range=180, stop_tol=70)),
 '舵輪 4 組、270°、轉向慢（150°/s）': ('sw', dict(SW, steer=np.radians(150))),
 '舵輪 3 組（同 HTX）、270°': ('sw', dict(SW, n_mod=3, mass=2.2)),
 # cheaper ways to widen the range, for comparison (planner acc 3.5 for swerve changed nothing)
 '麥克納姆輪、399 轉': ('mec', dict(motor='M399', G=21.3)),
 '麥克納姆輪、漏斗（開口 45 cm）': ('mec', dict(accept=0.19, mass=2.3)),
 '麥克納姆輪、399 轉＋漏斗': ('mec', dict(motor='M399', G=21.3, accept=0.19, mass=2.3)),
 '舵輪 4 組、270°＋漏斗': ('sw', dict(SW, accept=0.19, mass=2.55)),
}

def run(item):
    # same throws for every setting: trial j of bin i always uses seed 10000*i + j
    name, (kind, ch), N = item
    P = {**sp.BASE, 'G': 35, 'f': 246, 'mu': 0.5, **ch}; row = []
    sp.motor = getattr(wt, P.get('motor', 'M242'))
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            off = np.array([rr*np.cos(th), rr*np.sin(th)])
            hits += base.trial(rng, P, off, car_model=wt.CarPW(P) if kind == 'mec' else Swerve(P))
        row.append(hits/N)
    return f'{name:<30}' + '  '.join(f'{x:7.0%}' for x in row)

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(CFG)) as pool:
        for line in pool.imap(run, [(k, v, N) for k, v in CFG.items()]):
            print(line, flush=True)
