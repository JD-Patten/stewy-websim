# How found/T3.json (the page's "Fast walk") was made: python search_both.py out.json minutes start.json seed power_weight
# Needs sim.c with a settable position loop (setpd). Must be at least as fast as F in every direction on BOTH motor guesses, then faster, then cheaper and smoother
import sys,time,cma
from core import *; import rule as R, course as K
out,mins,start,seed,wp=sys.argv[1],float(sys.argv[2]),sys.argv[3],int(sys.argv[4]),float(sys.argv[5])
H=dict(arm=.0216,w0=5.1,fl=.05); n=K.norm; D=K.d
PD={'heavy':(1/np.radians(9),0.),'page':(1/(20*2*np.pi/4096),.08)}
A=[[D(0),D(90),n((1,0,.5)),(0,0,1)],[D(180),D(45),n((0,1,-.5)),D(270)],[D(135),(0,0,-1),n((-1,0,.5)),D(315)],[D(225),n((.7,.7,-.6)),D(30),(0,0,1)]]
segs=lambda c:[(.3,(0,0,0))]+[(2.0,x) for x in c]+[(.8,(0,0,0))]
G=[K.cmds(segs(c)) for c in A]
CO={'heavy':[H,{**H,'fr':.6,'ts':1.6,'base':.06},H,H],'page':[{},{},{'fr':.7},{}]}
def parts(l,c):
    r=[]
    for i,x in enumerate(c):
        a=.3+2*i; m=metrics(l,.005,a+.6,a+2); x=np.array(x,float); v=np.array([m['fwd']/80,m['left']/80,m['turn']/60]); k=np.linalg.norm(x); u=x/k
        r.append((v@u,np.linalg.norm(v-(v@u)*u),m))       # progress along the command (1 = 80 mm/s or 60 deg/s), and drift across it
    return r
FL=None
def many(X):
    s=np.zeros(len(X)); info=[]
    for mdl in PD:
        L.setpd(*PD[mdl]); o=run([R.play(x,g) for x in X for g in G],[cond(chk=10,**k) for k in CO[mdl]]*len(X),.005,2)
        for i in range(len(X)):
            for j,c in enumerate(A):
                l=o[4*i+j]
                if l[-1,4]>=180: s[i]-=500; continue
                aa=np.sqrt((np.diff(l[:,25:31],2,axis=0)**2).mean())/.005**2; s[i]-=.12*aa/8*4
                for q,(p,dr,m) in enumerate(parts(l,c)):
                    if FL is None: info.append(p); continue
                    f=FL[mdl][j][q]; s[i]+=(60*(p-f)-400*max(0,f*1.02-p)-40*dr-wp*m['power']*(1 if mdl=='heavy' else 2)-1.2*m['shake']-15*max(0,.5-m['clear'])-.7*max(0,m['basetilt']-4.5))/8
                e=l[-60:]; s[i]-=np.hypot(e[-1,0]-e[0,0],e[-1,1]-e[0,1])*1e3/4
    return s if FL else info
xF=np.array(json.load(open('found/F.json'))['x']); q=np.array(many([xF])).reshape(2,4,4); FL={'heavy':q[0],'page':q[1]}
x0=np.array(json.load(open(start))['x']); idx=np.r_[0:4,6:6+4*R.NW]; sc=np.r_[.06,.06,.06,.06,np.full(4*R.NW,1.5)]
f=lambda y:(lambda x:(x.__setitem__(idx,x0[idx]+y*sc),x)[1])(x0.copy())
t0=time.time(); print('F',many([xF])[0],'start',many([x0])[0],round(time.time()-t0,1),'s',flush=True)
es=cma.CMAEvolutionStrategy(np.zeros(len(idx)),.3,dict(popsize=18,seed=seed,verbose=-9)); g=0; best=-1e9
while time.time()-t0<mins*60:
    Y=es.ask(); s=many([f(y) for y in Y]); es.tell(Y,-s); g+=1; best=max(best,s.max())
    if g%10==0: json.dump(dict(x=list(f(es.result.xfavorite)),score=float(best)),open(out,'w')); print(g,round(time.time()-t0),round(best,1),round(es.sigma,3),flush=True)
