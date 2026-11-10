# 2026-11-04: is 40-50 cm limited by the prediction or by the car? Same throws as sim_swerve.
# Real system vs (a) landing point known at release, only the car limits; (b) known from the
# moment the first estimate comes out (camera delay kept, estimate noise removed); (c) real
# estimates with a car that has no acceleration limit. Then a timeline: when the estimate
# settles, and how long the car needs to get within the catch radius.
import sys, numpy as np
from multiprocessing import Pool
sys.path.insert(0, '.')
import sim_physics as sp
import sim_wheel_traction as wt
base = sp.base

CFG = {
 '目前（實際預測、實際的車）': ('car', dict()),
 '一出手就知道落點，實際的車': ('car', dict(oracle=0.0)),
 '第一次預測時就知道正確落點，實際的車': ('car', dict(oracle='first')),
 '實際預測，車子加速度不設限': ('ideal', dict(acc=50.0, vmax=5.0, tau=0.005)),
}

def params(ch):
    return {**sp.BASE, 'G': 35, 'f': 246, 'mu': 0.5, **ch}

def run(item):
    name, (kind, ch), N = item
    sp.motor = wt.M242
    P = params(ch); row = []
    for i, (a, b) in enumerate(base.bins):
        hits = 0
        for j in range(N):
            rng = np.random.default_rng(10000*i + j)
            rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
            off = np.array([rr*np.cos(th), rr*np.sin(th)])
            hits += base.trial(rng, P, off, car_model=wt.CarPW(P) if kind == 'car' else None)
        row.append(hits/N)
    return f'{name:<28}' + '  '.join(f'{x:7.0%}' for x in row)

def timeline(i, N):
    # real system, bin i: first estimate, estimate within 5 cm from then on, flight time
    sp.motor = wt.M242
    P = params({}); a, b = base.bins[i]; first, settle, T = [], [], []
    for j in range(N):
        rng = np.random.default_rng(10000*i + j)
        rr = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
        off = np.array([rr*np.cos(th), rr*np.sin(th)]); log = {}
        base.trial(rng, P, off, car_model=wt.CarPW(P), log=log)
        est = log['est']; T.append(log['T'])
        if not est: continue
        first.append(est[0]['t'])
        bad = [e['t'] for e in est if np.linalg.norm(e['target'] - off) > 0.05]
        later = [e['t'] for e in est if not bad or e['t'] > bad[-1]]
        settle.append(later[0] if later else log['T'])
    return np.median(first), np.median(settle), np.median(T)

def reach(d, direction):
    # car alone from rest, target d away: time until it is within the 14 cm catch radius
    sp.motor = wt.M242
    P = params({}); c = wt.CarPW(P); tgt = d*np.array(direction)/np.linalg.norm(direction); t = 0
    while np.linalg.norm(tgt - c.pos) > 0.14 and t < 2:
        e = tgt - c.pos; n = np.linalg.norm(e)
        c.step((e/n)*min(P['vmax'], np.sqrt(2*P['acc']*n)), 0.002); t += 0.002
    return t

if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    print('落點距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in base.bins))
    with Pool(len(CFG) + 2) as pool:
        tl = pool.starmap_async(timeline, [(3, N), (4, N)])
        for line in pool.imap(run, [(k, v, N) for k, v in CFG.items()]):
            print(line, flush=True)
        print()
        for (a, b), (t1, ts, T) in zip(base.bins[3:], tl.get()):
            print(f'{a*100:.0f}-{b*100:.0f} cm 中位數：第一次預測 {t1:.2f} s，誤差收斂到 5 cm 內 {ts:.2f} s，落地 {T:.2f} s')
    for d in (0.35, 0.45):
        print(f'車子從靜止到離 {d*100:.0f} cm 外的落點 14 cm 內：前進 {reach(d, (1, 0)):.2f} s、斜走 {reach(d, (1, 1)):.2f} s')
