# Run one throw with the physical car model, print the timeline and save an animated GIF.
# usage: python show_trial.py [offset_x offset_y] [seed]
import sys, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle
import sim_e2e as base
from sim_physics import Car, BASE

plt.rcParams['font.sans-serif'] = ['Heiti TC', 'Arial Unicode MS', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False
off = np.array([float(sys.argv[1]), float(sys.argv[2])]) if len(sys.argv) > 2 else np.array([0.20, -0.22])
seed = int(sys.argv[3]) if len(sys.argv) > 3 else 3
P = dict(BASE); log = {}
hit = base.trial(np.random.default_rng(seed), P, off, car_model=Car(P), log=log)
ball, T, land = log['ball'], log['T'], log['land']
car = np.array(log['car']); obs, est = log['obs'], log['est']

def car_at(t): return np.array([np.interp(t, car[:, 0], car[:, 1]), np.interp(t, car[:, 0], car[:, 2])])

# ---- text timeline
print(f'真實落點 ({land[0]*100:+.0f}, {land[1]*100:+.0f}) cm，離桶子原位 {np.linalg.norm(land)*100:.0f} cm；飛行 {T:.2f} s')
print(f'{"時間":>6} {"事件":<26} {"預測落點(cm)":>16} {"預測誤差":>8} {"車子位置(cm)":>16} {"車子離落點":>8}')
rows = [(o['t'], f"攝影機{'左右'[o['cam']]}拍到（{o['tf']:.3f}s 那張）", None) for o in obs] + \
       [(e['t'], f"更新預測（{e['n']} 個觀測）", e['target']) for e in est]
rows.sort(key=lambda r: r[0])
for t, ev, tg in rows:
    c = car_at(t)
    s_tg = f"({tg[0]*100:+5.0f},{tg[1]*100:+5.0f})" if tg is not None else ''
    s_err = f"{np.linalg.norm(tg-land)*100:5.1f} cm" if tg is not None else ''
    print(f'{t:6.3f} {ev:<26} {s_tg:>16} {s_err:>8} ({c[0]*100:+5.0f},{c[1]*100:+5.0f}) {np.linalg.norm(c-land)*100:6.1f} cm')
fc = log['final']
print(f'{T:6.3f} 垃圾落到桶口高度　　車子在 ({fc[0]*100:+.0f}, {fc[1]*100:+.0f})，差 {np.linalg.norm(fc-land)*100:.1f} cm → {"接到" if hit else "沒接到"}（要 ≤ 14 cm）')

# ---- animation
ts = np.arange(0, T + 0.0001, 0.01); ts = np.r_[ts, [T]*30]
fig = plt.figure(figsize=(12, 8), dpi=80)
axS = fig.add_subplot(2, 2, 1); axT = fig.add_subplot(2, 2, 2); axC = fig.add_subplot(2, 4, 5); axC2 = fig.add_subplot(2, 4, 6); axE = fig.add_subplot(2, 2, 4)
full = np.array([ball(t) for t in np.linspace(0, T, 100)])
def draw(i):
    t = ts[i]
    for a in (axS, axT, axC, axC2, axE): a.clear()
    b = ball(t); c = car_at(t)
    seen_est = [e for e in est if e['t'] <= t]; tg = seen_est[-1]['target'] if seen_est else None
    # side view
    axS.plot(full[:, 0], full[:, 2], ':', c='gray'); axS.plot(b[0], b[2], 'o', c='tab:orange', ms=9)
    axS.add_patch(plt.Rectangle((c[0]-0.175, -0.45), 0.35, 0.45, fc='tab:blue', alpha=.4))
    if tg is not None: axS.axvline(tg[0], c='tab:red', ls='--', lw=1)
    axS.set_xlim(-0.6, 2.5); axS.set_ylim(-0.5, 1.6); axS.set_aspect('equal'); axS.set_title(f'側視  t = {t:.2f} s')
    axS.set_xlabel('往丟的人方向 x (m)'); axS.set_ylabel('比桶口高 z (m)')
    # top view
    axT.plot(full[:, 0], full[:, 1], ':', c='gray'); axT.plot(b[0], b[1], 'o', c='tab:orange', ms=9)
    axT.add_patch(Circle(c, 0.175, fc='tab:blue', alpha=.35)); axT.add_patch(Circle(c, 0.14, fill=False, ec='tab:blue', ls=':'))
    axT.plot(land[0], land[1], 'x', c='k', ms=10, mew=2, label='真實落點')
    if seen_est:
        h = np.array([e['target'] for e in seen_est]); axT.plot(h[:, 0], h[:, 1], '.-', c='tab:red', alpha=.5, lw=1)
        axT.plot(tg[0], tg[1], '*', c='tab:red', ms=14, label='目前預測')
    ctr = car[car[:, 0] <= t]; axT.plot(ctr[:, 1], ctr[:, 2], c='tab:blue', lw=1)
    axT.set_xlim(-0.7, 0.7); axT.set_ylim(-0.7, 0.7); axT.set_aspect('equal'); axT.legend(loc='upper right', fontsize=8)
    axT.set_title('俯視（藍圈是桶子，虛線圈內落下算接到）'); axT.set_xlabel('x (m)'); axT.set_ylabel('y (m)')
    # camera images
    for ax, ci in ((axC, 1), (axC2, 0)):
        pts = [(o['u'], o['v']) for o in obs if o['cam'] == ci and o['t'] <= t]
        if pts: p = np.array(pts); ax.plot(p[:, 0], p[:, 1], 'o', c='tab:orange', ms=4); ax.plot(p[-1, 0], p[-1, 1], 'o', c='tab:red', ms=7)
        ax.set_xlim(-160, 160); ax.set_ylim(120, -120); ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
        ax.set_title(f"{'左右'[ci]}攝影機畫面（{len(pts)} 張抓到）", fontsize=10)
    # error vs time
    if seen_est:
        te = np.array([e['t'] for e in seen_est]); ee = np.array([np.linalg.norm(e['target']-land) for e in seen_est])
        axE.plot(te, ee*100, '.-', c='tab:red', label='預測落點的誤差')
    cc = car[car[:, 0] <= t]
    axE.plot(cc[:, 0], np.linalg.norm(cc[:, 1:]-land, axis=1)*100, c='tab:blue', label='車子離真實落點')
    axE.axhline(14, c='k', ls=':', lw=1); axE.text(0.01, 15, '14 cm 內接得到', fontsize=8)
    axE.set_xlim(0, T+0.02); axE.set_ylim(0, max(60, np.linalg.norm(land)*100+10)); axE.set_xlabel('離手後時間 (s)'); axE.set_ylabel('cm')
    axE.legend(loc='upper right', fontsize=8); axE.set_title('誤差隨時間')
    fig.tight_layout()
ani = FuncAnimation(fig, draw, frames=len(ts))
out = f'trial_{seed}.gif'
ani.save(out, writer=PillowWriter(fps=10)); print('動畫存到', out)
