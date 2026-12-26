"""Jump tests for Stewy V3: all six arms sweep down together. Same physics and servo loop as the walk.
Servo versions use the 7.4 V datasheet numbers; other ratios scale the C046 or C001 motor:
torque ~ N, speed ~ 1/N, reflected rotor inertia ~ N^2 (0.0062 kg m2 at 1:345 is an estimate)."""
import numpy as np, model as MD, mujoco, functools
KG=.0980665
DATA={'C001':dict(N=345,ts=19.5*KG,w0=np.pi/3/.192,ist=2.5),'C044':dict(N=191,ts=16*KG,w0=np.pi/3/.116,ist=3.8),'C046':dict(N=147,ts=14.4*KG,w0=np.pi/3/.094,ist=3.3)}
ARM0=.0062/345**2
def servo(name=None,N=None,base='C046',rotor=1.):
    if name: b=dict(DATA[name])
    else: a=DATA[base]; b=dict(N=N,ts=a['ts']*N/a['N'],w0=a['w0']*a['N']/N,ist=a['ist'])
    b['arm']=ARM0*b['N']**2*rotor; b['fl']=.03*b['N']/345; return b
@functools.lru_cache(200)
def mdl(total):
    """scale printed body + head (servos, arms and rods are fixed) to hit a total mass in kg"""
    fixed=.862-.25-.15; k=(total-fixed)/.40
    if k<.05: raise ValueError('lighter than the motors, arms and rods alone')
    return MD.build(None,.25*k,.15*k)[1]
SG=np.array([-1,1,-1,1,-1,1.]); ST=2*np.pi/4096
def ids(m):
    J=[mujoco.mj_name2id(m,3,f'servo{i}_joint') for i in range(6)]
    return m.jnt_qposadr[J],m.jnt_dofadr[J],mujoco.mj_name2id(m,1,'base'),mujoco.mj_name2id(m,1,'head')
def jump(s,total=.862,up=-40.,down=70.,hold=.35,tuck=-20.,release=.0,secs=1.3,fr=1.,trace=False,relax=True,sup=None):
    """up: arm angle to wind up to (deg, + is down). down: push target. tuck: where the arms go once airborne.
    sup: current limit of the whole supply (A); motors share it"""
    m=mdl(round(total,4)); qa,va,b,h=ids(m); m.dof_armature[va]=s['arm']; m.dof_frictionloss[va]=s['fl']; m.geom_friction[:,0]=np.where(m.geom_contype>0,1.05*fr,m.geom_friction[:,0])
    mujoco.mj_setConst(m,mujoco.MjData(m)); d=mujoco.MjData(m); mujoco.mj_forward(m,d); M=m.body_mass.sum(); con=np.where(m.geom_contype==2)[0]
    kp=1/(20*ST); n=int(secs*1000); t0=hold; air=0; out=[]; vto=0; peakI=0; E=0; fly=False; tf=None; zt=0; maxz=0; clr=0; fmax=0; fland=0; t_air=0; best_air=0; tilt=0
    for k in range(n):
        t=k*.001
        if t<t0: g=up*min(1,t/(t0*.7)); 
        elif not fly: g=down
        else: g=tuck
        q=d.qpos[qa]; w=d.qvel[va]; e=np.round(SG*np.radians(g)/ST)*ST-np.round(q/ST)*ST
        du=np.clip(np.where(np.abs(e)<=ST*1.0001,0,kp*e-.08*w),-1,1); r=np.clip(du-w/s['w0'],-1,1)
        It=np.abs(r*du).sum()*s['ist']
        if sup and It>sup: r=r*sup/It; It=sup
        d.ctrl[:]=s['ts']*r; peakI=max(peakI,It); 
        if t>=t0 and not fly: E+=max(0,(du*r).sum())*s['ist']*7.4*.001
        mujoco.mj_step(m,d); f=0
        for j in range(d.ncon):
            c=np.zeros(6); mujoco.mj_contactForce(m,d,j,c); f+=c[0]
        com=(m.body_mass[1:]@d.xipos[1:])[2]/M
        if t>t0: fmax=max(fmax,f) if not fly else fmax
        if fly: fland=max(fland,f)
        if t>t0 and d.ncon==0:
            t_air+=1
            if t_air==4 and not fly and np.degrees(SG@d.qpos[qa])/6>5: fly=True; tf=t; zt=com; 
            best_air=max(best_air,t_air)
        else: t_air=0
        if fly: maxz=max(maxz,com); 
        if t>t0:
            if d.ncon==0: clr=max(clr,lowest(m,d,con))   # lowest point of any foot or boot
        tilt=max(tilt,np.degrees(np.arccos(min(1,d.xmat[b][8]))))
        if trace: out.append([t,com,d.xpos[b][2],d.xpos[h][2],np.degrees(SG@d.qpos[qa])/6,f,It,g])
    r=dict(rise=1e3*max(0,maxz-zt),air=best_air,clear=1e3*clr,peakA=peakI,E=E,fmax=fmax/(M*9.81),fland=fland/(M*9.81),tilt=tilt,mass=M)
    return (r,np.array(out)) if trace else r
def lowest(m,d,con):
    z=9.
    for g in con:
        if m.geom_type[g]==2: z=min(z,d.geom_xpos[g][2]-m.geom_size[g][0])
        else:
            i=m.geom_dataid[g]; a=m.mesh_vertadr[i]; v=m.mesh_vert[a:a+m.mesh_vertnum[i]]; z=min(z,(v@d.geom_xmat[g].reshape(3,3)[2]).min()+d.geom_xpos[g][2])
    return z
def best(s,total=.862,ups=(0,-25,-50,-70),downs=(35,55,72),**k):
    R=[(jump(s,total,up=u,down=w,**k),u,w) for u in ups for w in downs]
    i=max(range(len(R)),key=lambda j:R[j][0]['rise']+.3*R[j][0]['clear']); return dict(R[i][0],up=R[i][1],down=R[i][2])
