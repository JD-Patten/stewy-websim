import os,sys,ctypes,json,time,subprocess,numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)) if '__file__' in globals() else '/home/claude/stewy-websim/v3/rl/unified'
sys.path.insert(0,HERE); import model as MD, mujoco
SO=HERE+f'/sim_{int(os.path.getmtime(HERE+"/sim.c"))}.so'
def compile_():
    P=os.path.dirname(mujoco.__file__); so=[f for f in os.listdir(P) if f.startswith('libmujoco.so.')][0]
    r=subprocess.run(['gcc','-O3','-march=native','-shared','-fPIC','-I'+P+'/include',HERE+'/sim.c','-o',SO,P+'/'+so,'-Wl,-rpath,'+P,'-lm','-lpthread'],capture_output=True,text=True)
    if r.returncode: raise SystemExit(r.stderr)
if not os.path.exists(SO): compile_()
if not os.path.exists(HERE+'/build_v3.xml'): MD.build(HERE+'/build_v3.xml')
L=ctypes.CDLL(SO); D=ctypes.POINTER(ctypes.c_double); I=ctypes.POINTER(ctypes.c_int); NL,NC=32,10
_p=np.fromfile(HERE+'/build_v3.xml.pairs',np.int32); assert L.init((HERE+'/build_v3.xml').encode(),_p.ctypes.data_as(I),len(_p)//2)==0
L.setdt.argtypes=[ctypes.c_double]; L.setpd.argtypes=[ctypes.c_double]*2
L.batch.argtypes=[D,I,I,ctypes.c_int,ctypes.c_double,D,D,ctypes.c_int]
def cond(fr=1.,base=0.,head=0.,ts=1.91,w0=5.45,arm=.0062,fl=.03,chk=0,ist=2.5,delay=0): return np.array([fr,base,head,ts,w0,arm,fl,chk,ist,delay],float)
def run(goals,conds,dt=.02,nt=2):
    """goals: list of [steps,6] servo goals (rad); conds: list of cond() -> list of logs"""
    n=np.array([len(g) for g in goals],np.int32); off=np.concatenate([[0],np.cumsum(n)[:-1]]).astype(np.int32)
    G=np.ascontiguousarray(np.concatenate(goals),float); C=np.ascontiguousarray(np.array(conds),float); o=np.zeros((int(n.sum()),NL))
    L.batch(G.ctypes.data_as(D),off.ctypes.data_as(I),n.ctypes.data_as(I),len(n),dt,C.ctypes.data_as(D),o.ctypes.data_as(D),nt)
    return [o[a:a+b] for a,b in zip(off,n)]
# ---- last night's three separate gaits, as servo goals
S=MD.S; GEO=MD.G; ZH=MD.ZH
def ikrow(q): r=S.solve_ik(GEO,q[0],q[1],q[2]+ZH,*q[3:]); return np.radians([0 if a is None else max(-80,min(80,a)) for a in r.angles])
OLD={k:np.array(v['table']) for k,v in json.load(open(HERE+'/../../policies/v3_gaits.json'))['gaits'].items()}
OLDA={k:np.array([ikrow(q) for q in t]) for k,t in OLD.items()}
sm=lambda t:np.clip(t,0,1)**2*(3-2*np.clip(t,0,1))
def metrics(l,dt,a=0,b=None):
    """walk quality between seconds a and b. Speeds are in the robot's own (turning) frame, forward = -x"""
    i,j=int(a/dt),int(b/dt) if b else len(l); w=l[i:j]; T=(len(w)-1)*dt; yaw=np.unwrap(w[:,3]); dx,dy=np.diff(w[:,0]),np.diff(w[:,1]); 
    # average heading over a gait cycle would lag; use a smoothed yaw so waddle isn't counted as speed
    k=max(1,int(.7/dt)); ys=np.convolve(np.pad(yaw,(k//2,k-1-k//2),mode='edge'),np.ones(k)/k,'valid')[:-1]
    f=-(np.cos(ys)*dx+np.sin(ys)*dy); s=(-np.sin(ys)*dx+np.cos(ys)*dy); P=w[:,9].sum()/ (len(w)*dt)
    return dict(fwd=1e3*f.sum()/T,left=-1e3*s.sum()/T,turn=np.degrees(yaw[-1]-yaw[0])/T,power=P,copper=w[:,10].sum()/(len(w)*dt),slipW=w[:,11].sum()/(len(w)*dt),
      headtilt=np.sqrt((w[:,8]**2).mean()),basetilt=np.sqrt((w[:,4]**2).mean()),bob=1e3*w[:,7].std(),shake=np.sqrt((w[:,17]**2).mean()),bshake=np.sqrt((w[:,16]**2).mean()),peak=w[:,12].max(),load=np.sqrt(w[:,13].mean()),clear=1e3*w[:,14].min(),rod=w[:,15].max())
