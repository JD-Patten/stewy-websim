import os,sys,json,math,numpy as np,mujoco
sys.path.insert(0,os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../../build')); import harness as H, os
from gait import *
from scipy.optimize import least_squares
def v2(name):
    pol=H.Policy(os.path.join(H.WEB,'policies',name+'.json'));P=pol.p;m=mujoco.MjModel.from_xml_path(os.path.join(H.WEB,'stewy.xml'));d=mujoco.MjData(m)
    meta=json.load(open(os.path.join(H.WEB,'stewy_meta.json')))['servo_joints'];ja=[m.jnt_qposadr[m.joint(n).id] for n in meta];va=[m.jnt_dofadr[m.joint(n).id] for n in meta]
    mujoco.mj_forward(m,d);sv=H.Servos(m.opt.timestep,d.qpos[ja].copy());ob,A=P['obs'],P['action'];th=math.radians(ob['forward_direction_deg']);cmd=[ob['forward_speed']*math.cos(th)*10,ob['forward_speed']*math.sin(th)*10]
    f=np.zeros(6);ph=0;feet=[g for g in range(m.ngeom) if (m.geom(g).name or '').startswith('root_foot')];tips=[m.geom(n.replace('servo_revolute_','')+'_arm0').id for n in meta]
    F=[];Tt=[];Q=[];Z=[];X=[];TP=[]
    for k in range(400):
        c=[]
        for p in ob['clock_periods']: a=2*math.pi*ph/p;c+=[math.sin(a),math.cos(a)]
        f=f+A['filter_alpha']*(np.clip(pol(cmd+c),-1,1)-f);t=H.ik(np.array(A['pose_center'])+f*np.array(A['pose_scale']));ph=(ph+.02)%2
        ct=set()
        for _ in range(10):
            d.ctrl[:]=sv.torque(t,d.qpos[ja],d.qvel[va]);mujoco.mj_step(m,d)
            for i in range(d.ncon): ct|={d.contact[i].geom1,d.contact[i].geom2}
        F.append([g in ct for g in feet]);Tt.append([g in ct for g in tips])
        R=d.xmat[1].reshape(3,3); b=d.xpos[1]
        # tip bottom below the plane of the feet, in the base frame (mm): how far each arm reaches down past the soles
        TP.append([-(((R.T@(d.geom_xpos[g]-b))[2]-.006)-(0.00122246-.004))*1000 for g in tips]); Q.append(d.qpos[ja].copy());Z.append(b[2]*1000);X.append(b[:2]*1000)
    return map(np.array,(F,Tt,TP,Q,Z,X)),P
if __name__=='__main__':
  for n in ('walk_fss','walk_fss_b'):
    (F,T,TP,Q,Z,X),P=v2(n);s=slice(200,300)
    print('\n==',n,'speed',np.linalg.norm(X[399]-X[199])/4,'heading',math.degrees(math.atan2(*(X[399]-X[199])[::-1])))
    for lab,M in(('foot',F),('tip ',T)):
        for i in range(6): print(lab,i,''.join('#' if v else '.' for v in M[s][::2,i]), f'{M[s][:,i].mean()*100:.0f}%')
    print('reach past soles (mm) max',TP[s].max(0).round(1),'min',TP[s].min(0).round(1),'base height',Z[s].min().round(1),Z[s].max().round(1))
