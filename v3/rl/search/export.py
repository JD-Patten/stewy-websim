from gait import *
names={'forward':'m_fwd','back':'m_back','turn':'turn'}; out={'about':"Head motions for Stewy V3's gaits, 50 Hz. Rows: x, y, z (mm), roll, pitch, yaw (deg) from home, base frame. Found in simulation by rl/search; not yet tried on a real robot.",'dt':.02,'gaits':{}}
conds={'normal':[1,0,0,1],'very slippery':[.35,0,0,1],'grippier':[1.3,0,0,1],'+200 g':[1,.15,.05,1],'motors 25% weaker':[1,0,0,.75],'all bad':[.5,.15,.05,.75]}
for n,f in names.items():
    d=json.load(open(os.path.join(HERE,'found',f+'.json'))); T=table(np.array(d['p']),d['kind']); o=batch([T],np.array(list(conds.values()),float),8)[0]
    print(n,'cycle',len(T)*.02,'s  collisions on every frame:',collide(T,len(T)))
    for c_,r in zip(conds,o): print(f'   {c_:18s} forward {-r[0]:7.1f} side {r[1]:5.1f} mm/s  turn {r[2]:5.1f}/s  tilt {r[3]:.1f} bob {r[4]:.1f}  torque {r[6]/1.91*100:.0f}%')
    out['gaits'][n]={'speed':round(float(o[0][2] if n=='turn' else abs(o[0][0])),1),'table':[[round(float(v),2) for v in r] for r in T]}
json.dump(out,open(os.path.join(RL,'../policies/v3_gaits.json'),'w'),separators=(',',':'))
