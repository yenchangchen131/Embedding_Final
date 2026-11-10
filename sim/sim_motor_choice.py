# Catch rate with the XYT (新永泰) JGA25-370 12 V vendor table (xytmotors.com, 2026-11-03)
# plugged into sim_physics. 1260 and 1285 are two windings of the same motor.
import sys, numpy as np
sys.path.insert(0, '.')
import sim_physics as sp
base = sp.base
def mk(tau_kgcm, rpm, i_s):
    return lambda G: dict(tau_s=tau_kgcm*0.0981, w0=rpm*2*np.pi/60, i_s=i_s, J=2e-7*G*G)
CFG = {
 '原假設 1:15（294 rpm, 1.8 kgcm, 1.0 A）': (None, 15),
 '1260 款 1:21.3（280 rpm, 1.7 kgcm, 1.3 A）': (mk(1.7, 280, 1.3), 21.3),
 '1285 款 1:21.3（399 rpm, 2.4 kgcm, 1.5 A）': (mk(2.4, 399, 1.5), 21.3),
 '1285 款 1:35（242 rpm, 3.9 kgcm, 1.5 A）': (mk(3.9, 242, 1.5), 35),
 '1260 款 1:9.6（620 rpm, 0.8 kgcm, 1.3 A）': (mk(0.8, 620, 1.3), 9.6),
}
orig = sp.motor
N = 200
print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
for name, (m, G) in CFG.items():
    sp.motor = m or orig
    P = dict(sp.BASE, G=G); rng = np.random.default_rng(1); row = []
    for a, b in base.bins:
        hits = 0
        for _ in range(N):
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            hits += sp.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]))
        row.append(hits/N)
    print(f'{name:<40}', '  '.join(f'{x:7.0%}' for x in row), flush=True)
