from gait import *
C=json.load(open('mimic.json'))
def project(P,flip=1):
    n=len(P); best=None
    for sh in range(n):
        q=np.roll(P,-sh,0)/UN; w=2*np.pi*np.arange(n)/n; p=[(n/50-1.5)/.4]; 
        for a in (0,2,4): p+=[q[:,a].mean()]+[c for h in (2,4) for c in (2*np.mean(q[:,a]*np.sin(h*w))*(1 if h<3 else 2),2*np.mean(q[:,a]*np.cos(h*w))*(1 if h<3 else 2))]
        for a in (1,3,5): p+=[c for h in (1,3) for c in (2*np.mean(q[:,a]*np.sin(h*w))*(1 if h<3 else 2),2*np.mean(q[:,a]*np.cos(h*w))*(1 if h<3 else 2))]
        r=np.sum((table(np.array(p),'glide')/UN-q)**2)/np.sum((q-q.mean(0))**2)
        if best is None or r<best[0]: best=(r,p)
        break   # the harmonics absorb any shift
    return best
for key,out in(('walk_fss_1.0_2','m_fwd'),('walk_fss_b_1.0_2','m_back')):
    r,p=project(np.array(C[key])); T=table(np.array(p),'glide'); o=batch([T])[0]
    print(out,'lost in making it symmetric',round(r,2),np.round(o[:,:8],1).tolist(),'coll',collide(T,20)); json.dump({'p':p},open(out+'0.json','w'))
