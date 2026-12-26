import sys,time,json,cma; from gait import *
kind,sgn,mins,seed,out=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]),int(sys.argv[4]),sys.argv[5]
warm=json.load(open(sys.argv[6]))['p'] if len(sys.argv)>6 else None
def score(o,tab):
    v=sgn*o[:,0] if kind=='glide' else 1.6*np.minimum(o[:,2],45)+.1*o[:,2]
    dr=np.abs(o[:,1])+2*np.abs(o[:,2]) if kind=='glide' else np.hypot(o[:,0],o[:,1])*2
    j=np.abs(np.diff(tab,n=2,axis=0,append=tab[:2]))*np.array([1,1,1,.8,.8,.8]); rough=j.max()
    s=v-.7*dr-1.6*np.maximum(0,o[:,3]-5)-1.0*np.maximum(0,o[:,4]-5)-.35*o[:,5]*(kind=='glide')-60*o[:,7]-6*np.maximum(0,o[:,6]-.8)
    return .5*s.mean()+.5*s.min()-6*max(0,rough-1.2)
t0=time.time(); best=(-1e9,None); r=0
while time.time()-t0<mins*60:
    x0=np.zeros(NP[kind]) if warm is None else np.array(warm); 
    if warm is None: x0[1]=-.8
    es=cma.CMAEvolutionStrategy(x0,.9 if warm is None else .25,{'popsize':18,'seed':seed*100+r+1,'verbose':-9,'bounds':[-4.5,4.5]}); g0=0; hist=[]
    while time.time()-t0<mins*60 and not es.stop():
        X=es.ask(); T=[table(np.array(x),kind) for x in X]; O=batch(T,secs=4); s=np.array([score(o,t) for o,t in zip(O,T)])
        for i in np.argsort(-s)[:9]:
            c_=collide(T[i],20); s[i]-=150*c_
        es.tell(X,list(-s)); i=int(s.argmax()); hist.append(s[i]); g0+=1
        if s[i]>best[0] and collide(T[i],40)==0:
            best=(s[i],X[i]); json.dump({'kind':kind,'sgn':sgn,'score':float(s[i]),'p':[float(v) for v in X[i]],'o':O[i].tolist()},open(out,'w'))
        if g0%15==0: print(f'{time.time()-t0:.0f}s r{r} g{g0} pop {s[i]:.1f} best {best[0]:.1f}',flush=True)
        if g0==45 and warm is None and max(hist)<.5*best[0] and r>0: break
        if len(hist)>90 and max(hist[-45:])<max(hist[:-45])+.3: break
    r+=1
o=json.load(open(out)); print('DONE',out,o['score'],np.round(o['o'],1).tolist())
