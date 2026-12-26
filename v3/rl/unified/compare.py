"""Old separate gaits vs the one walk, driven through the same sequence of directions."""
from course import *
class OldWalker:            # v3/js/gait.js: fades to a standstill (0.3 s), swaps recording, fades in (0.5 s)
    def __init__(s): s.cur=None; s.amp=0; s.i=0
    def step(s,want):
        if s.cur==want and want: s.amp=min(1,s.amp+.02/.5)
        else:
            s.amp=max(0,s.amp-.02/.3)
            if s.amp==0: s.cur=want; s.i=0
        if not s.cur: return np.zeros(6)
        n,k,mir=s.cur; T=OLD[n]; p=T[s.i%len(T)]*sm(np.array(s.amp)); s.i+=1; m=-1 if mir else 1
        a=np.radians(120*k); x,y=p[0],p[1]*m; Z=S.rz(a); Rm=Z@S.pose_matrix(p[3]*m,p[4],p[5]*m)@Z.T
        r=[np.degrees(np.arctan2(Rm[2,1],Rm[2,2])),np.degrees(np.arcsin(-Rm[2,0])),np.degrees(np.arctan2(Rm[1,0],Rm[0,0]))]
        return ikrow([Z[0,0]*x+Z[0,1]*y,Z[1,0]*x+Z[1,1]*y,p[2],*r])
SEQ=[(.4,None,(0,0,0),'stand'),(3,('forward',0,0),d(0),'forward'),(2.5,('turn',0,0),(0,0,1),'turn left'),(3,('back',2,0),d(60),'60° left'),(3,('back',0,0),d(180),'back'),(2.5,('turn',0,1),(0,0,-1),'turn right'),(3,('forward',0,0),d(0),'forward'),(1.5,None,(0,0,0),'stop')]
def old_goals():
    w=OldWalker(); return np.array([w.step(g) for T,g,_,_ in SEQ for _ in range(int(round(T/.02)))])
def new_goals(x): return R.play(x,cmds([(T,c) for T,_,c,_ in SEQ]))
def motion(l,dt,win=.25):
    """how much he is getting done: walking speed plus turning, both as a share of full speed"""
    k=int(win/dt); yaw=np.unwrap(l[:,3]); v=np.hypot(l[k:,0]-l[:-k,0],l[k:,1]-l[:-k,1])/win*1e3/80; w=np.abs(np.degrees(yaw[k:]-yaw[:-k]))/win/60
    return np.arange(len(v))*dt+win/2,np.maximum(v,w)
