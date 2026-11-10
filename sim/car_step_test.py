# Step response of the physical car model alone: time to move 30 cm forward / sideways / diagonal.
import numpy as np
from sim_physics import Car, BASE, CFG
for name, ch in list(CFG.items())[:6]:
    P = dict(BASE, **ch); out = []
    for d in ([0.3, 0], [0, 0.3], [0.212, 0.212]):
        c = Car(P); tgt = np.array(d); t = 0; dt = 0.002; amax = 0; v_prev = np.zeros(2)
        while np.linalg.norm(tgt - c.pos) > 0.02 and t < 2:
            e = tgt - c.pos; n = np.linalg.norm(e)
            vdes = (e/n)*min(P['vmax'], np.sqrt(2*P['acc']*n))
            c.step(vdes, dt); amax = max(amax, np.linalg.norm(c.v - v_prev)/dt); v_prev = c.v.copy(); t += dt
        out.append(f'{t:.2f}s')
    m = Car(P)
    print(f'{name:<34} 前 {out[0]}  側 {out[1]}  斜 {out[2]}   等效質量 {m.meff:.2f} kg')
