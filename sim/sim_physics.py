# Same catch simulation as sim_e2e.py, but the car is a physical model instead of a fixed
# acceleration: total mass, 4 mecanum wheels, JGA25-370 torque-speed line, battery sag,
# rolling resistance, traction limit and per-wheel speed control.
import numpy as np, sys
import sim_e2e as base

g = 9.8
# JGA25-370 at 12 V, 1:35 gearbox (vendor table): 126 rpm no-load, 4.2 kg*cm stall, 1 A stall.
# Other ratios scale as stall torque ~ G, no-load speed ~ 1/G (same motor, gearbox losses ignored).
def motor(G):
    return dict(tau_s=4.2*0.0981*G/35, w0=126*2*np.pi/60*35/G, i_s=1.0, J=2e-7*G*G)

class Car:
    def __init__(s, P):
        s.P = P; s.v = np.zeros(2); s.pos = np.zeros(2)
        m = motor(P['G']); s.m = m
        r = P['r']
        # reflected rotor and wheel inertia added as equivalent mass
        s.meff = P['mass'] + 4*(m['J'] + 0.5*P['m_wheel']*r*r)/r**2
    def step(s, vdes, dt):
        P, m, r = s.P, s.m, s.P['r']
        K = np.array([[1, -1], [1, 1], [1, 1], [1, -1]])    # wheel speed = K @ v / r
        w = K @ s.v / r; wd = K @ vdes / r
        vb = P['vbat']
        duty = np.clip(wd/(m['w0']*vb/12) + P['kp']*(wd - w), -1, 1)
        for _ in range(2):                                 # battery sag: iterate once
            frac = duty*vb/12 - w/m['w0']                  # torque-speed line
            tau = m['tau_s']*frac; cur = m['i_s']*frac
            cur = np.clip(cur, -P['ilim'], P['ilim']); tau = m['tau_s']*cur/m['i_s']
            vb = P['vbat'] - P['rint']*np.abs(cur).sum()
        F = P['eta']*(K.T @ tau)/r
        sp = np.linalg.norm(s.v)
        if sp > 1e-3: F -= P['crr']*P['mass']*g*s.v/sp
        Fmax = P['mu']*P['mass']*g
        if np.linalg.norm(F) > Fmax: F *= Fmax/np.linalg.norm(F)
        s.v = s.v + F/s.meff*dt; s.pos = s.pos + s.v*dt

def trial(rng, P, off):
    # reuse base.trial's vision/estimation loop by swapping in a car stepping function
    return base.trial(rng, P, off, car_model=Car(P))

BASE = dict(base.BASE, acc=2.5, vmax=1.5,                         # planner limits
            mass=2.2, r=0.04, m_wheel=0.09, G=15, eta=0.7, crr=0.05, mu=0.5,
            vbat=11.1, rint=0.15, ilim=2.5, kp=0.3)
CFG = {
  '基準：2.2 kg、80 mm 輪、1:15（約 290 rpm）': {},
  '1:9.6（約 460 rpm）': dict(G=9.6),
  '1:21（約 200 rpm）': dict(G=21),
  '1:35（約 126 rpm）': dict(G=35),
  '車重 3.0 kg': dict(mass=3.0),
  '60 mm 輪': dict(r=0.03),
  '電池剩 3.3 V／顆（9.9 V）': dict(vbat=9.9),
  '塑膠滾子 μ=0.3': dict(mu=0.3),
}
if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 300
    bins = base.bins
    print('落點離桶子原位的距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in bins))
    for name, ch in CFG.items():
        P = dict(BASE, **ch); rng = np.random.default_rng(1); row = []
        for a, b in bins:
            hits = 0
            for _ in range(N):
                rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
                hits += trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]))
            row.append(hits/N)
        print(f'{name:<34}', '  '.join(f'{x:7.0%}' for x in row), flush=True)
