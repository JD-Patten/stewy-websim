from mimic import *
# V3: lowest boot point past the soles vs servo angle, per leg
m=mujoco.MjModel.from_xml_path(os.path.join(RL,'stewy_v3.xml')); d=mujoco.MjData(m)
A=np.radians(np.arange(-80,81,1.)); R3=np.zeros((6,len(A)))
for i in range(6):
    gid=m.geom(f'boot{i}').id; me=m.geom_dataid[gid]; V=m.mesh_vert[m.mesh_vertadr[me]:m.mesh_vertadr[me]+m.mesh_vertnum[me]]
    for j,a in enumerate(A):
        mujoco.mj_resetData(m,d); d.qpos[m.joint(f'servo{i}_joint').qposadr[0]]=a; mujoco.mj_kinematics(m,d)
        w=V@d.geom_xmat[gid].reshape(3,3).T+d.geom_xpos[gid]; R3[i,j]=-(w[:,2].min())*1000   # soles sit at z=0
print('V3 reach past soles: home',R3[:,80].round(1),'max',R3.max(1).round(1),'at',np.degrees(A[R3.argmax(1)]))
def angles_for(reach):   # reach (n,6) by V3 leg -> angles rad
    out=np.zeros_like(reach)
    for i in range(6):
        j=int(R3[i].argmax()); lo=int(R3[i].argmin()); r=np.arange(min(j,lo),max(j,lo)+1); y=R3[i,r]; o=np.argsort(y); out[:,i]=np.interp(reach[:,i],y[o],A[r][o])
    return out
def fk(ang):
    P=np.zeros((len(ang),6)); x=np.zeros(6)
    for k,a in enumerate(ang):
        def f(p):
            q=S.solve_ik(g,p[0]*10,p[1]*10,ZH+p[2]*10,p[3]*8,p[4]*8,p[5]*8); return np.array([(v if v is not None else 100)*D2 for v in q.angles])-a
        D2=np.pi/180; s=least_squares(f,x,method='lm',max_nfev=60); x=s.x; P[k]=x*UN
    return P
if __name__=='__main__':
  C={}
  for n in ('walk_fss','walk_fss_b'):
    (F,T,TP,Q,Z,X),_=v2(n); s=slice(200,300); fw=TP[s][:,H.PERM]           # reach by firmware leg
    for scale in (1.0,1.2):
      for k in range(3):
        idx=[[0,1,2,3,4,5],[2,3,4,5,0,1],[4,5,0,1,2,3]][k]; r=fw[:,idx]*scale
        a=angles_for(np.minimum(r,R3.max(1)-.5)); P_=fk(a); o,tr=one(P_,8); sp=np.hypot(o[0],o[1]); C[f'{n}_{scale}_{k}']=P_.tolist()
        print(n,scale,k,f'V3 {sp:.0f} mm/s heading from front {((math.degrees(math.atan2(o[1],o[0]))-180+180)%360)-180:.0f} yaw {o[2]:.1f}/s tilt {o[3]:.1f} bob {o[4]:.1f} pen {o[7]:.2f} coll {collide(P_,20):.2f}')
  json.dump(C,open('mimic.json','w'))
