import numpy as np
from core import *; import rule as R
def cmds(segs,dt=.005): return np.concatenate([np.tile(np.array(c,float),(int(round(T/dt)),1)) for T,c in segs])
def d(deg,s=1.,w=0): a=np.radians(deg); return (s*np.cos(a),s*np.sin(a),w)   # 0 = forward, 90 = left
VF,VW=110.,60.                    # what a full stick should mean: mm/s, deg/s
def norm(c):
    c=np.asarray(c,float); r=np.linalg.norm(c); return c/r if r>1 else c
W5=.5
COURSES=[
 ([(.3,(0,0,0)),(2.4,d(0)),(2.4,d(30)),(2.4,d(60)),(.9,(0,0,0))],dict()),
 ([(.3,(0,0,0)),(2.1,d(15)),(2.3,norm((1,0,W5))),(1.9,(0,0,1)),(2.3,norm((-1,0,W5))),(.9,(0,0,0))],dict(fr=.85)),
 ([(.3,(0,0,0)),(2.1,d(45)),(2.3,norm(d(30,1,-W5))),(2.0,(.5,0,0)),(2.3,norm(d(90,1,W5))),(1.6,(0,0,.5))],dict()),
 ([(.3,(0,0,0)),(2.1,d(60)),(1.9,(0,0,1)),(2.1,d(0)),(2.1,d(30)),(.9,(0,0,0))],dict(fr=.6,base=.06,head=.02,ts=1.7)),
]
class Eval:
    def __init__(s,courses=COURSES,dt=.005,tau=R.TAU_C,chk=10,wt=None):
        s.dt=dt; s.co=courses; s.c=[]; s.conds=[cond(chk=chk,**k) for _,k in courses]; s.F=[]
        s.wt=dict(track=100,power=1.6,shake=1.5,bshake=2.,bt=.7,ht=.9,clear=5.,ripple=8.,stop=1.)|(wt or {})
        for segs,_ in courses:
            u=cmds(segs,dt); c=np.zeros_like(u); a=1-np.exp(-dt/(tau/2)); s1=np.zeros(3); s2=np.zeros(3)
            for i in range(len(u)): s1=s1+(u[i]-s1)*a; s2=s2+(s1-s2)*a; c[i]=s2
            s.c.append(c); s.F.append(R.feats(c))
    def goals(s,x):
        W=x[6:].reshape(R.NF,R.NW); out=[]
        for c,F in zip(s.c,s.F):
            ph=R.clock(x,c,s.dt); A0=F@W                        # n,6,NW
            B=(A0*R.waves(ph[:,None]+np.array([0,R.OFF]*3))).sum(-1); out.append(np.radians(np.clip(B,-78,78))*R.SG)
        return out
    def score(s,logs,detail=False):
        tot=0; w=s.wt; rows=[]
        for (segs,_),l in zip(s.co,logs):
            if l[-1,4]>=180: tot-=300; continue
            t=0; sc=0;Tm=0
            for T,c in segs[1:]:
                c=np.asarray(c,float); a,b=t+segs[0][0],t+segs[0][0]+T; t+=T
                if not c.any():      # stopping: be still soon after the stick is let go
                    q=l[int((a+.55)/s.dt):int(b/s.dt)]; mv=np.hypot(q[-1,0]-q[0,0],q[-1,1]-q[0,1])*1e3; r=w['stop']*(mv*1.+np.sqrt((q[:,17]**2).mean())*4+q[:,9].sum()/(len(q)*s.dt)); sc-=r; rows.append(('stop',r,{})); continue
                m=metrics(l,s.dt,a+.6,b); e=np.array([m['fwd']/VF-c[0],m['left']/VF-c[1],m['turn']/VW-c[2]]); n=np.linalg.norm(c)
                q=l[int((a+.3)/s.dt):int(b/s.dt)]; k=int(.25/s.dt); sp=np.hypot(q[k:,0]-q[:-k,0],q[k:,1]-q[:-k,1])/.25*1e3/VF; m['ripple']=sp.std()*(n and np.hypot(c[0],c[1])>.1)
                r=w['track']*(1-np.sqrt((e**2).sum()+1e-4)/n)*n**.5-w['power']*m['power']-w['shake']*m['shake']-w['bshake']*m['bshake']-w['bt']*max(0,m['basetilt']-4)-w['ht']*max(0,m['headtilt']-3)-w['clear']*max(0,.7-m['clear'])-2*max(0,m['rod']-80)-w['ripple']*m['ripple']*3
                sc+=r*T/2.2; rows.append((tuple(np.round(c,2)),r,m))
            tot+=sc
        return (tot/len(s.co)/4,rows) if detail else tot/len(s.co)/4
    def many(s,X):
        G=[];C=[]
        for x in X: G+=s.goals(x); C+=s.conds
        o=run(G,C,s.dt); k=len(s.co); return np.array([s.score(o[i*k:i*k+k]) for i in range(len(X))])
def short(T=1.7): # quicker courses for the early search
    n=norm; return [
     ([(.3,(0,0,0)),(T+.3,d(0)),(T,d(30)),(T,d(60)),(T,n((1,0,W5)))],dict()),
     ([(.3,(0,0,0)),(T+.3,d(45)),(T,n((-1,0,W5))),(T,(0,0,1)),(T,d(15)),(.8,(0,0,0))],dict(fr=.8)),
     ([(.3,(0,0,0)),(T+.3,n(d(30,1,-W5))),(T,(.5,0,0)),(T,n(d(90,1,W5))),(T,d(60))],dict(fr=.7,ts=1.75,base=.04))]
