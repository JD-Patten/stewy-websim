"""python export.py found/X.json : write the walk the page (and later the ESP32) plays"""
import json,sys,numpy as np,rule as R
x=np.array(json.load(open(sys.argv[1]))['x']); W=x[6:].reshape(R.NF,R.NW); keep=[k for k in range(R.NF) if np.abs(W[k]).max()>1e-3]
json.dump(dict(about="Stewy V3's one walk: rl/unified/rule.py. waves[k] = [mean, sin1..H, cos1..H] in degrees of arm-down angle for leg feature k. Found in simulation; not yet tried on a real robot.",
  dt=.005,tau=R.TAU_C,limit=78,harmonics=R.H,pairOffset=float(R.OFF),phase0=round(float(x[4]),4),freq=[round(float(v),4) for v in x[:4]],
  waves=[[round(float(v),3) if k in keep else 0 for v in W[k]] for k in range(R.NF)],speed=dict(forward=float(sys.argv[2]) if len(sys.argv)>2 else 80,turn=float(sys.argv[3]) if len(sys.argv)>3 else 60),source=sys.argv[1],stick=[[0,0],[.07,.2],[.24,.3],[.48,.4],[.64,.5],[.73,.6],[.87,.8],[1,1]]),open('../../policies/v3_walk.json','w'),separators=(',',':'))
print('feature waves kept',keep)
