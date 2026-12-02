# 2026-12-02: Why the car backed off on every throw. Generates pixel observations with one camera
# mounting and fits them with another (pinhole, no distortion, linear fit with known g), to see
# which mistake in the firmware's camera model puts the landing behind the car.
# Result: sim/camera_model_error_result.txt
import numpy as np
g=9.81; f=135.; cx,cy=120,88
def R(t):
    a=np.radians(t); fwd=np.array([np.cos(a),0,np.sin(a)]); right=np.array([0,-1,0.])
    return np.c_[right,np.cross(fwd,right),fwd]
def cams(base,x,z,tilt): return [(np.array([x,s*base/2,z]),R(tilt)) for s in (1,-1)]
def project(c,Rm,p):
    q=Rm.T@(p-c);
    if q[2]<=0: return None
    u=cx+f*q[0]/q[2]; v=cy+f*q[1]/q[2]
    return (u,v) if 0<=u<240 and 0<=v<176 else None
def ray(c,Rm,u,v):
    d=Rm@np.array([(u-cx)/f,(v-cy)/f,1]); return c,d/np.linalg.norm(d)
def fit(obs):
    A=[];b=[]
    for t,c,d in obs:
        P=np.eye(3)-np.outer(d,d)
        M=np.c_[np.eye(3),t*np.eye(3)]
        A.append(P@M); b.append(P@(c-np.array([0,0,-0.5*g*t*t])))
    s=np.linalg.lstsq(np.vstack(A),np.concatenate(b),rcond=None)[0]
    p0,v0=s[:3],s[3:]
    # land at z=0 descending
    a,bb,cc=-0.5*g,v0[2],p0[2]; disc=bb*bb-4*a*cc
    t=(-bb-np.sqrt(disc))/(2*a)
    return p0[:2]+v0[:2]*t
rng=np.random.default_rng(1)
def run(real,model,xform=lambda u,v:(u,v),swap=False):
    res=[]
    for land in [(0,0),(0.3,0),(0,0.3)]:
        p0=np.array([2.2,0,0.6]); T=0.85; L=np.array([*land,0.])
        v0=(L-p0-np.array([0,0,-0.5*g*T*T]))/T; obs=[]
        for k in range(14):
            t=k/30; p=p0+v0*t+np.array([0,0,-0.5*g*t*t])
            for ci,(c,Rm) in enumerate(real):
                uv=project(c,Rm,p)
                if uv: obs.append((t,(1-ci) if swap else ci,*xform(*uv)))
        if len(obs)<4: res.append('看不到'); continue
        o=[(t,*ray(model[ci][0],model[ci][1],u,v)) for t,ci,u,v in obs]
        res.append(str(np.round(fit(o)*100).astype(int)))
    return '  '.join(res)
for rt in (40,60):
  real=cams(0.27,0.15,-0.05,rt)
  for mt in (0,rt):
    m=cams(0.30,0.18,0.05,mt)
    print(f'實際{rt}° 程式{mt}°  正常      ',run(real,m))
    print(f'實際{rt}° 程式{mt}°  A B 對調 ',run(real,m,swap=True))
    print(f'實際{rt}° 程式{mt}°  上下顛倒 ',run(real,m,lambda u,v:(240-u,176-v)))
    print(f'實際{rt}° 程式{mt}°  左右鏡像 ',run(real,m,lambda u,v:(240-u,v)))
