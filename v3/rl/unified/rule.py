"""One walking rule for all six legs.
Steering command c = (forward, left, turn), each about -1..1. Every leg sees the command from its own
place on the body (its frame is turned with the leg pair and mirrored for the odd leg of each pair),
then plays   down-angle = e(|c|) * sum_k feature_k(c, leg) * wave_k(phase + half a cycle for odd legs).
So the 120-degree and left-right symmetry of the body holds exactly, every direction and every mix of
walking and turning is one continuous family, and |c| -> 0 fades smoothly into standing."""
import numpy as np
SG=np.array([-1,1,-1,1,-1,1.])           # servo angle = SG * down-angle
AZ=np.radians([120,120,0,0,-120,-120]); HS=np.array([1,-1,1,-1,1,-1.])
H=4; NF=12; NW=2*H+1; NP=NF*NW+6
OFF=np.pi                                  # phase between the two legs of a mirrored pair
TAU_C=.18                                 # s, how fast the steering command is followed
def feats(c):
    """c [...,3] -> [...,6 legs,NF]"""
    c=np.asarray(c,float); ux,uy=-c[...,0:1],-c[...,1:2]; w=c[...,2:3]*HS
    p=np.cos(AZ)*ux+np.sin(AZ)*uy; t=(-np.sin(AZ)*ux+np.cos(AZ)*uy)*HS
    rho=np.sqrt(ux**2+uy**2+w**2)+1e-9; one=np.ones_like(p)
    e=1-np.exp(-(rho/.25)**2); r1=1/rho; r2=r1*r1
    q=np.stack([one*e, p*e, t*e, w*e, (p*p-t*t)*r1*e, 2*p*t*r1*e, (p*p+t*t)*r1*e, w*w*r1*e, p*w*r1*e, t*w*r1*e, (p**3-3*p*t*t)*r2*e, (3*p*p*t-t**3)*r2*e],-1)
    return q
def waves(ph):
    k=np.arange(1,H+1); a=ph[...,None]*k
    return np.concatenate([np.ones(ph.shape+(1,)),np.sin(a),np.cos(a)],-1)
def freq(x,c):
    v=np.hypot(c[...,0],c[...,1]); w=np.abs(c[...,2]); return np.clip(x[0]+x[1]*v+x[2]*w+x[3]*v*w,.4,2.2)
def clock(x,c,dt):
    """the walk's clock: runs while steering, and waits at the same start pose while standing"""
    s=np.cumsum(freq(x,c))*dt*2*np.pi; i=np.arange(len(c)); r=np.maximum.accumulate(np.where(np.linalg.norm(c,axis=1)<.01,i,0)); return s-s[r]+x[4]
def play(x,cmds,dt=.005,tau=TAU_C,full=False,lim=78):
    """x: NP params; cmds [n,3] raw steering at dt -> servo goals [n,6] rad"""
    W=x[6:].reshape(NF,NW); n=len(cmds); c=np.zeros((n,3)); s1=np.zeros(3); s2=np.zeros(3); a=1-np.exp(-dt/(tau/2))
    for i in range(n): s1=s1+(cmds[i]-s1)*a; s2=s2+(s1-s2)*a; c[i]=s2     # two-pole smoothing: no jerk when the stick moves
    ph=clock(x,c,dt)
    P=ph[:,None]+np.array([0,OFF]*3); B=np.einsum('nlk,kw,nlw->nl',feats(c),W,waves(P))
    A=np.radians(np.clip(B,-lim,lim)); return (A*SG,c,ph) if full else A*SG
