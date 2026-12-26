"""Build the test model: stewy_v3.xml plus the CAD-fitted self-collision hulls (massless, no contact),
used only for clearance checks. Also variants for the jump study."""
import json,os,re,sys,numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); RL=os.path.dirname(HERE); sys.path.insert(0,RL)
import stewy_v3 as S, mujoco
G=S.make_geometry(); ZH=S.home_height(G); BZ=.0239
def build(out=None, base_mass=.25, head_mass=.15, servo_mass=.055, friction=None):
    x=open(RL+'/stewy_v3.xml').read()
    m0=mujoco.MjModel.from_xml_string(x); d0=mujoco.MjData(m0); mujoco.mj_forward(m0,d0)
    sc=S.SelfCollision(G,ZH,margin=1.0,joint_limit=90); names={}; mesh=[]; add={}
    data=json.load(open(RL+'/../models/collision.json'))
    for k,p in enumerate(data['pieces']):
        b=mujoco.mj_name2id(m0,mujoco.mjtObj.mjOBJ_BODY,p['body']); w=np.array(p['points'],float)/1000+[0,0,BZ]
        loc=(w-d0.xpos[b])@d0.xmat[b].reshape(3,3)
        names[k]=f'h{k}'; mesh.append(f'<mesh name="h{k}" vertex="{" ".join(f"{v:.6f}" for v in loc.ravel())}" inertia="convex"/>')
        add.setdefault(p['body'],[]).append(f'<geom name="h{k}" type="mesh" mesh="h{k}" contype="0" conaffinity="0" density="0" rgba="0 0 0 0"/>')
    r=data['rod']
    for i in range(6): add.setdefault(f'rod{i}',[]).append(f'<geom name="hr{i}" type="capsule" fromto="0 0 {(r["start"]+4)/1000} 0 0 {(r["length"]-r["end"]-4)/1000}" size="{r["radius"]/1000}" contype="0" conaffinity="0" density="0" rgba="0 0 0 0"/>')
    x=x.replace('</asset>','\n'.join(mesh)+'</asset>')
    for b,gs in add.items():
        i=x.index(f'<body name="{b}"'); j=x.index('>',i)+1; x=x[:j]+''.join(gs)+x[j:]
    x=x.replace('mass="0.25" diaginertia="0.000283 0.000283 0.000417"',f'mass="{base_mass}" diaginertia="{.000283*base_mass/.25} {.000283*base_mass/.25} {.000417*base_mass/.25}"')
    x=x.replace('mass="0.15" diaginertia="0.000165 0.000153 0.000263"',f'mass="{head_mass}" diaginertia="{.000165*head_mass/.15} {.000153*head_mass/.15} {.000263*head_mass/.15}"')
    x=x.replace('mass="0.055"',f'mass="{servo_mass}"')
    part={**{f'h{k}':p['part'] for k,p in enumerate(data['pieces'])},**{f'hr{i}':f'rod-{i}' for i in range(6)}}
    inv={}
    for n,p in part.items(): inv.setdefault(p,[]).append(n)
    # same pair list as the page (pairs touching at home by design are left out)
    pairs=[]; shapes=sc.shapes; idn={id(s):(f'h{i}' if i<len(data['pieces']) else f'hr{i-len(data["pieces"])}') for i,s in enumerate(shapes)}
    for a,b in sc.pairs: pairs.append((idn[id(a)],idn[id(b)]))
    m=mujoco.MjModel.from_xml_string(x)
    P=np.array([[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,a),mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,b)] for a,b in pairs],np.int32)
    if out: open(out,'w').write(x); P.tofile(out+'.pairs')
    return x,m,P
if __name__=='__main__':
    x,m,P=build(HERE+'/build_v3.xml'); print('mass',m.body_mass.sum(),'pairs',len(P))
    d=mujoco.MjData(m); mujoco.mj_forward(m,d)
    for i in range(6):
        b=mujoco.mj_name2id(m,1,f'arm{i}'); R=d.xmat[b].reshape(3,3); print(i,'servo',(d.xpos[b]*1000).round(1),'arm dir',R[:,1].round(3),'d/da',R[:,2].round(3))
    ds=[mujoco.mj_geomDistance(m,d,a,b,.05,None) for a,b in P]; print('min clearance at home mm',min(ds)*1000)
