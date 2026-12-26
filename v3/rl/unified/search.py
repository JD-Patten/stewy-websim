"""python search.py OUT MINUTES SEED key=val ...   CMA-ES on the shared leg rule"""
import sys,json,time,numpy as np,cma
out,mins,seed=sys.argv[1],float(sys.argv[2]),int(sys.argv[3]); o=dict(a.split('=') for a in sys.argv[4:])
import rule as R
if 'off' in o: R.OFF=float(o['off'])
import core as C, course as Q
NT=int(o.get('nt',2)); _r=C.run; Q.run=lambda g,c,dt:_r(g,c,dt,NT)
C.L.setdt(float(o.get('h',.002)))
wt={k[2:]:float(v) for k,v in o.items() if k.startswith('w_')}
if 'vf' in o: Q.VF=float(o['vf'])
if 'vw' in o: Q.VW=float(o['vw'])
if o.get('co')=='both':   # half the courses on the faster-geared C046 motor
    import jump; m=jump.servo('C046'); m.pop('N',0)
    for i in (1,2): Q.COURSES[i]=(Q.COURSES[i][0],dict(Q.COURSES[i][1],**m))
ev=Q.Eval(Q.short() if o.get('co','short')=='short' else Q.COURSES,wt=wt)
x0=np.load(o['x0']) if o['x0'].endswith('.npy') else np.array(json.load(open(o['x0']))['x'])
sc=np.concatenate([[.12,.12,.12,.08,.5,1e-9],np.tile([2.5]+[3/h**.6 for h in range(1,R.H+1)]*2,R.NF)])*float(o.get('sig',1))
if 'mask' in o: keep=set(map(int,o['mask'].split(','))); m=np.array([k in keep for k in range(R.NF)]); sc[6:]*=np.repeat(np.where(m,1,1e-9),R.NW); x0=x0.copy(); x0[6:]*=np.repeat(m,R.NW)
free=np.where(sc>1e-6)[0]
def full(z): x=x0.copy(); x[free]+=z*sc[free]; return x
es=cma.CMAEvolutionStrategy(np.zeros(len(free)),float(o.get('s0',.35)),{'popsize':int(o.get('pop',18)),'seed':seed,'verbose':-9,'CMA_diagonal':int(o.get('diag',60))})
t0=time.time(); best=(-1e9,None); hist=[]; g=0
while time.time()-t0<mins*60:
    Z=es.ask(); s=ev.many([full(z) for z in Z]); reg=.004*np.array([np.abs(full(z)[6:]).sum() for z in Z]); es.tell(Z,list(-(s-reg))); g+=1
    i=int(s.argmax()); hist.append([time.time()-t0,float(s[i]),float(np.median(s))])
    if g%10==0:
        xm=full(es.mean); sm=ev.many([xm])[0]
        if sm>best[0]: best=(sm,xm)
        print(f'{time.time()-t0:.0f}s g{g} best {s[i]:.1f} med {np.median(s):.1f} mean {sm:.1f} sig {es.sigma:.3f}',flush=True)
    if s[i]>best[0]: best=(s[i],full(Z[i]))
    if g%10==0 or time.time()-t0>=mins*60: json.dump(dict(x=list(map(float,best[1])),score=float(best[0]),off=R.OFF,opts=o,hist=hist),open(out,'w'))
print('DONE',out,best[0],g)
