import ctypes,json,sys,numpy as np,os
HERE=os.path.dirname(os.path.abspath(__file__)); RL=os.path.dirname(HERE); sys.path.insert(0,RL); import stewy_v3 as S
L=ctypes.CDLL(os.path.join(HERE,'sim.so')); D=ctypes.POINTER(ctypes.c_double); I=ctypes.POINTER(ctypes.c_int)
g=S.make_geometry(); ZH=S.home_height(g); c=lambda a:a.ctypes.data_as(D)
_s=np.array(g.servo_pts,float).copy();_t=np.array(g.top_pts,float).copy();_r=np.array(g.servo_rots,float).copy()
L.init.argtypes=[ctypes.c_char_p,D,D,D,ctypes.c_double]; assert L.init(os.path.join(RL,'stewy_v3.xml').encode(),c(_s),c(_t),c(_r),ZH)==0
L.batch.argtypes=[D,I,I,ctypes.c_int,D,ctypes.c_int,ctypes.c_double,D]; L.one.argtypes=[D,ctypes.c_int,ctypes.c_double,D,D,D]
NOM=np.array([[1.,0,0,1]]); CONDS=np.array([[1.,0,0,1],[.6,.05,.05,.9]])
UN=np.array([10,10,10,8,8,8.])
def batch(tabs,conds=CONDS,secs=5):
    n=np.array([len(t) for t in tabs],np.int32); off=np.concatenate([[0],np.cumsum(n)[:-1]]).astype(np.int32); T=np.ascontiguousarray(np.concatenate(tabs),float); o=np.zeros((len(tabs)*len(conds),12)); cc=np.ascontiguousarray(conds)
    L.batch(c(T),off.ctypes.data_as(I),n.ctypes.data_as(I),len(tabs),c(cc),len(conds),secs,c(o)); return o.reshape(len(tabs),len(conds),12)
def one(tab,secs=8,cond=NOM[0]):
    o=np.zeros(12);n=len(tab);tr=np.zeros((2*50+n*4+int(secs*50)+500,4));L.one(c(np.ascontiguousarray(tab)),n,secs,c(cond.copy()),c(o),c(tr));k=50+n+round(secs*50/n)*n;return o,tr[:k]
# params -> pose table. kinds: glide (straight walk), turn
def table(p,kind):
    T=np.clip(1.5+.4*p[0],.8,2.6); n=int(round(T*50)); n+=n%2; w=2*np.pi*np.arange(n)/n; q=np.zeros((n,6)); i=1
    def ser(hs,mean):
        nonlocal i; v=np.zeros(n)
        if mean: v+=p[i]; i+=1
        for h in hs: v+=(p[i]*np.sin(h*w)+p[i+1]*np.cos(h*w))/(1 if h<3 else 2); i+=2
        return v
    if kind=='glide':
        for a in (0,2,4): q[:,a]=ser((2,4),True)
        for a in (1,3,5): q[:,a]=ser((1,3),False)
    elif kind=='turn':
        q[:,2]=ser((1,2,3),True); q[:,5]=ser((1,2,3),False)
    return q*UN
NP={'glide':28,'turn':14}
SC=None
def collide(tab,k=16):
    global SC
    if SC is None: SC=S.SelfCollision(g,ZH,margin=1.0,joint_limit=90)
    bad=0; idx=np.linspace(0,len(tab),k,endpoint=False).astype(int)
    for j in idx:
        x,y,z,r,p,w=tab[j]; q=S.solve_ik(g,x,y,z+ZH,r,p,w)
        if not q.in_limit or not SC.check(x,y,z+ZH,r,p,w,q).ok: bad+=1
    return bad/k
