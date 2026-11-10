# 2026-11-03 feasibility check with the parts actually being bought:
# XIAO OV2640 lens is ~78 deg diagonal (~66 deg horizontal, f~246 px at 320 wide) instead of the
# 90 deg assumed elsewhere; RWG mecanum wheels have plastic rollers (mu~0.3); motor = XYT 1285 1:35.
import sys, numpy as np
sys.path.insert(0, '.')
import sim_physics as sp
base = sp.base
m1285_35 = lambda G: dict(tau_s=3.9*0.0981, w0=242*2*np.pi/60, i_s=1.5, J=2e-7*G*G)
sp.motor = m1285_35
CFG = {
 '242 轉、視角 90°（原假設）、μ 0.5': dict(G=35),
 '242 轉、視角 66°（OV2640 實際）': dict(G=35, f=246),
 '242 轉、視角 66°、塑膠滾子 μ 0.3': dict(G=35, f=246, mu=0.3),
 '242 轉、視角 66°、μ 0.3、車重 2.4 kg': dict(G=35, f=246, mu=0.3, mass=2.4),
}
N = int(sys.argv[1]) if len(sys.argv) > 1 else 200
print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
for name, ch in CFG.items():
    P = dict(sp.BASE, **ch); rng = np.random.default_rng(1); row = []
    for a, b in base.bins:
        hits = 0
        for _ in range(N):
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            hits += sp.trial(rng, P, np.array([rr*np.cos(th), rr*np.sin(th)]))
        row.append(hits/N)
    print(f'{name:<34}', '  '.join(f'{x:7.0%}' for x in row), flush=True)
