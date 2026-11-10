# End-to-end catch simulation: two unsynchronized cameras on the bin rim, joint 3D-parabola fit
# from rays, latency, calibration error, vibration, missed detections, mecanum car with accel limit.
import numpy as np, sys, math
g = 9.8

def drag_path(z0, L, apex, k, dt=0.002):
    # throw in its vertical plane with air drag -k|v|v (x along the throw, z up): find the launch
    # velocity that still peaks at apex and lands L away, then sample the path every dt to z = 0
    def run(u, w, h, keep=False):
        x, z, t, zmax = 0.0, z0, 0.0, z0; out = [(0.0, 0.0, z0)]
        def a(u, w):
            s = math.hypot(u, w); return -k*s*u, -g - k*s*w
        while t < 3:
            a1 = a(u, w); a2 = a(u + h/2*a1[0], w + h/2*a1[1])
            a3 = a(u + h/2*a2[0], w + h/2*a2[1]); a4 = a(u + h*a3[0], w + h*a3[1])
            x2 = x + h/6*(6*u + h*(a1[0] + a2[0] + a3[0])); z2 = z + h/6*(6*w + h*(a1[1] + a2[1] + a3[1]))
            u, w = u + h/6*(a1[0] + 2*a2[0] + 2*a3[0] + a4[0]), w + h/6*(a1[1] + 2*a2[1] + 2*a3[1] + a4[1])
            if z2 < 0 and t > 0.05:
                fr = z/(z - z2); out.append((t + fr*h, x + fr*(x2 - x), 0.0))
                return x + fr*(x2 - x), zmax, out
            x, z, t = x2, z2, t + h; zmax = max(zmax, z)
            if keep: out.append((t, x, z))
        return x, zmax, out
    u, w = L/0.8, math.sqrt(2*g*max(apex - z0, 0.05))
    for _ in range(20):                                   # Newton on (u, w)
        xl, zm, _ = run(u, w, 0.005)
        r1, r2 = xl - L, zm - apex
        if abs(r1) < 1e-3 and abs(r2) < 1e-3: break
        e = 1e-4; xa, za, _ = run(u + e, w, 0.005); xb, zb, _ = run(u, w + e, 0.005)
        j11, j12, j21, j22 = (xa - xl)/e, (xb - xl)/e, (za - zm)/e, (zb - zm)/e
        det = j11*j22 - j12*j21
        u, w = u - (j22*r1 - j12*r2)/det, w - (j11*r2 - j21*r1)/det
    return map(np.array, zip(*run(u, w, dt, keep=True)[2]))

def rot(ax, ay, az):
    cx, sx, cy, sy, cz, sz = np.cos(ax), np.sin(ax), np.cos(ay), np.sin(ay), np.cos(az), np.sin(az)
    Rx = np.array([[1,0,0],[0,cx,-sx],[0,sx,cx]]); Ry = np.array([[cy,0,sy],[0,1,0],[-sy,0,cy]]); Rz = np.array([[cz,-sz,0],[sz,cz,0],[0,0,1]])
    return Rz @ Ry @ Rx

def trial(rng, P, off, car_model=None, log=None):
    F, f, W, H = P['fps'], P['f'], P.get('W', 320), P.get('H', 240)
    fish = P.get('fisheye', False)    # equidistant fisheye lens instead of a pinhole
    tilt = np.radians(P.get('tilt', 45))   # cameras look toward the thrower, tilted up
    # world: x toward thrower, y left, z up; origin = bin center at rim height, t=0 release
    # camera base orientation: optical axis = (cos tilt, 0, sin tilt); columns = right, down, forward in world
    fwd = np.array([np.cos(tilt), 0, np.sin(tilt)]); right = np.array([0, -1, 0]); down = np.cross(fwd, right)
    Rc0 = np.c_[right, down, fwd]
    cams = []
    # default: two cameras B apart; P['cam_list'] = [(position, orientation)] for other setups
    setup = P.get('cam_list') or [(np.array([0.0, side*P['B']/2, 0.05]), Rc0) for side in (+1, -1)]
    for pos, Rc in setup:
        err = rot(*rng.normal(0, np.radians(P['calib']), 3))   # true orientation differs from calibrated one
        cams.append(dict(pos=np.asarray(pos, float), R_true=err @ Rc, R_cal=Rc, phase=rng.uniform(0, 1/F)))
    # throw
    D = 2.0 + rng.uniform(-0.3, 0.3); ang = np.radians(rng.uniform(-15, 15))
    p0 = np.array([D*np.cos(ang), D*np.sin(ang), 0.6 + rng.uniform(-0.1, 0.1)])
    apex = 1.1 + P.get('apex_add', 0) + rng.uniform(-0.3, 0.3); vz = np.sqrt(2*g*(apex - p0[2]))
    T = (vz + np.sqrt(vz**2 + 2*g*p0[2]))/g
    land = off; vxy = (land - p0[:2])/T
    prior = None
    kd = 1 + rng.normal(0, P['size_err']) if P.get('size_err') else 1.0   # real size / assumed size
    if P.get('sig_p0'):
        # pre-release: ball held near the release point for ~5 frames; triangulate it with the same
        # (mis)calibrated cameras, so the prior carries the same calibration bias as the flight rays
        rays = []
        for c in cams:
            pc = c['R_true'].T @ (p0 - c['pos'])
            u, v = f*pc[0]/pc[2] + rng.normal(0, P['spx']/np.sqrt(5)), f*pc[1]/pc[2] + rng.normal(0, P['spx']/np.sqrt(5))
            d = c['R_cal'] @ np.array([u/f, v/f, 1.0]); rays.append((c['pos'], d/np.linalg.norm(d)))
        (o1, d1), (o2, d2) = rays
        M = np.c_[d1, -d2]; s12, *_ = np.linalg.lstsq(M, o2 - o1, rcond=None)
        prior = 0.5*(o1 + s12[0]*d1 + o2 + s12[1]*d2) + rng.normal(0, P.get('hand', 0.03), 3)
    def ball(t): return np.array([p0[0]+vxy[0]*t, p0[1]+vxy[1]*t, p0[2]+vz*t-0.5*g*t*t])
    if P.get('drag_k'):   # light ball: same apex and landing point, but the path bends under drag
        L = np.linalg.norm(land - p0[:2]); hd = (land - p0[:2])/L
        tt, xx, zz = drag_path(p0[2], L, apex, P['drag_k'])
        T = tt[-1]
        def ball(t): return np.r_[p0[:2] + hd*np.interp(t, tt, xx), np.interp(t, tt, zz)]
    if log is not None: log.update(ball=ball, T=T, land=land, cams=[c['pos'] for c in cams], obs=[], est=[], car=[])
    # car state (2D)
    dt = 0.002; car = np.zeros(2); vel = np.zeros(2); vcmd = np.zeros(2)
    obs = []           # (t, origin, dir) in world, as computed by the robot (with odometry error)
    events = []        # (available_time, t_frame, cam_index)
    for ci, c in enumerate(cams):
        tf = c['phase']
        while tf < T - P.get('blind_last', 0):   # blind_last: no frames in the last seconds of flight
            if rng.random() > P['miss']:
                events.append((tf + 1/F + P['proc'], tf, ci))
            tf += 1/F
    events.sort()
    hist_t, hist_car = [], []
    target = None; ei = 0; t = 0.0
    while t < T:
        hist_t.append(t); hist_car.append(car.copy())
        if log is not None and len(hist_t) % 5 == 1: log['car'].append((t, *car))
        while ei < len(events) and events[ei][0] <= t:
            _, tf, ci = events[ei]; ei += 1
            c = cams[ci]
            k = min(int(tf/dt), len(hist_car)-1); cpos = hist_car[k]; moving = np.linalg.norm(vel) > 0.05
            cam_w = c['pos'] + np.r_[cpos, 0]
            b = ball(tf) - cam_w
            R = c['R_true']
            if moving: R = rot(*rng.normal(0, np.radians(P['vib']), 3)) @ R
            pc = R.T @ b
            if pc[2] <= 0: continue
            if fish:   # image radius = f * angle from the optical axis
                th = np.arccos(pc[2]/np.linalg.norm(pc)); ph = np.arctan2(pc[1], pc[0])
                u = f*th*np.cos(ph) + rng.normal(0, P['spx']); v = f*th*np.sin(ph) + rng.normal(0, P['spx'])
            else:
                u = f*pc[0]/pc[2] + rng.normal(0, P['spx']); v = f*pc[1]/pc[2] + rng.normal(0, P['spx'])
            size = f*P.get('ball_d', 0.07)*kd/np.linalg.norm(b)
            if abs(u) > W/2 or abs(v) > H/2 or size < 2: continue
            if fish:
                th = np.hypot(u, v)/f; ph = np.arctan2(v, u)
                d = c['R_cal'] @ np.array([np.sin(th)*np.cos(ph), np.sin(th)*np.sin(ph), np.cos(th)])
            else:
                d = c['R_cal'] @ np.array([u/f, v/f, 1.0]); d /= np.linalg.norm(d)
            rm = None
            if P.get('size_px'):   # range from the ball's apparent diameter (7 cm), size noise in px
                sm = size + rng.normal(0, P['size_px']); rm = f*P.get('ball_d', 0.07)/sm if sm > 1 else None
            est_cpos = cpos*(1 + rng.normal(0, P['odo']))           # odometry error
            obs.append((tf, c['pos'] + np.r_[est_cpos, 0], d, ci, rm))
            if log is not None: log['obs'].append(dict(t=t, tf=tf, cam=ci, u=u, v=v))
            ready = len(obs) >= P.get('min_obs', 5) and (len({o[3] for o in obs}) == len(cams) or prior is not None)
            if ready:
                # weighted least squares: each ray residual is a perpendicular distance (m), so
                # weight it by 1/(range * angular noise); range comes from a first unweighted pass
                sig_ang = np.hypot(P['spx']/f, np.radians(P['calib']))
                sol = None
                for _pass in range(2):
                    A, bb = [], []
                    for (to, o, dd, _, rm) in obs:
                        # cross(dd, p0 + v t + g_term - o) = 0, unknowns [p0(3), v(3)]
                        Cx = np.array([[0,-dd[2],dd[1]],[dd[2],0,-dd[0]],[-dd[1],dd[0],0]])
                        rng_m = 2.0 if sol is None else max(0.2, np.linalg.norm(sol[:3] + sol[3:]*to + [0, 0, -0.5*g*to*to] - o))
                        w = 1/(rng_m*sig_ang)
                        A.append(np.c_[Cx, Cx*to]*w); bb.append(Cx @ (o - np.array([0, 0, -0.5*g*to*to]))*w)
                        if rm is not None:
                            # dd . (p0 + v t + g_term - o) = measured range; its noise grows with range^2
                            sr = rm**2*P['size_px']/(f*P.get('ball_d', 0.07))
                            A.append(np.r_[dd, dd*to][None, :]/sr); bb.append(np.array([rm + dd @ o + 0.5*g*to*to*dd[2]])/sr)
                    if prior is not None:
                        # pre-release tracking: release point known to sig_p0; typical vertical speed
                        A.append(np.c_[np.eye(3), np.zeros((3, 3))]/P['sig_p0']); bb.append(prior/P['sig_p0'])
                        A.append(np.array([[0, 0, 0, 0, 0, 1.0]])/P['sig_vz']); bb.append(np.array([3.0/P['sig_vz']]))
                    sol, *_ = np.linalg.lstsq(np.vstack(A), np.concatenate(bb), rcond=None)
                q0, qv = sol[:3], sol[3:]
                disc = qv[2]**2 + 2*g*q0[2]
                if disc > 0:
                    Te = (qv[2] + np.sqrt(disc))/g
                    target = q0[:2] + qv[:2]*Te
                    if log is not None: log['est'].append(dict(t=t, n=len(obs), target=target.copy(), Te=Te))
        # P['oracle']: a number = the true landing point is known from that time on;
        # 'first' = known from the moment the first real estimate comes out
        orc = P.get('oracle')
        if orc is not None and ((orc == 'first' and target is not None) or (orc != 'first' and t >= orc)):
            target = land
        if car_model is not None:
            vdes = np.zeros(2)
            if target is not None:
                e = target - car_model.pos; n = np.linalg.norm(e)
                if n > 1e-4: vdes = (e/n)*min(P['vmax'], np.sqrt(2*P['acc']*n))
            car_model.step(vdes, dt); car = car_model.pos.copy(); vel = car_model.v.copy(); t += dt
            continue
        if target is not None:
            e = target - car
            n = np.linalg.norm(e)
            vdes = (e/n)*min(P['vmax'], np.sqrt(2*P['acc']*n)) if n > 1e-4 else np.zeros(2)
            dv = vdes - vcmd; dvmax = P['acc']*dt
            if np.linalg.norm(dv) > dvmax: dv *= dvmax/np.linalg.norm(dv)
            vcmd += dv
        vel += (vcmd - vel)*dt/P['tau']
        car += vel*dt; t += dt
    if log is not None: log['car'].append((T, *car)); log['final'] = car.copy()
    return np.linalg.norm(ball(T)[:2] - car) <= P.get('accept', 0.14)

BASE = dict(fps=25, f=160, B=0.30, spx=0.7, miss=0.10, calib=0.5, vib=0.3, odo=0.03, proc=0.008,
            acc=2.0, vmax=1.0, tau=0.05)
CFG = {
  '基準（25fps、校正誤差0.5°、加速度2）': {},
  '理想（無校正誤差、不震、不漏抓）': dict(calib=0, vib=0, miss=0, odo=0),
  '15 fps': dict(fps=15),
  '30 fps': dict(fps=30),
  '60 fps（OV5640）': dict(fps=60),
  '校正誤差 1°': dict(calib=1.0),
  '校正誤差 0.2°': dict(calib=0.2),
  '加速度 1.5': dict(acc=1.5),
  '加速度 3': dict(acc=3.0, vmax=1.3),
  '基線 20 cm': dict(B=0.20),
  '出手前就追蹤': dict(sig_p0=0.06, sig_vz=1.0),
  '出手前就追蹤＋60 fps': dict(sig_p0=0.06, sig_vz=1.0, fps=60),
}
bins = [(0, .1), (.1, .2), (.2, .3), (.3, .4), (.4, .5)]
if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 300
    print('落點離桶子原位的距離 →', '  '.join(f'{a*100:.0f}-{b*100:.0f}cm' for a, b in bins))
    print(f"{'不移動':<34}", '  '.join(f'{(1.0 if b<=0.14 else max(0,(0.14**2-a**2)/(b**2-a**2))):7.0%}' for a, b in bins))
    for name, ch in CFG.items():
        P = dict(BASE, **ch); rng = np.random.default_rng(1); row = []
        for a, b in bins:
            hits = 0
            for _ in range(N):
                r = np.sqrt(rng.uniform(a*a, b*b)); th = rng.uniform(0, 2*np.pi)
                hits += trial(rng, P, np.array([r*np.cos(th), r*np.sin(th)]))
            row.append(hits/N)
        print(f'{name:<34}', '  '.join(f'{x:7.0%}' for x in row), flush=True)
