"""Pose is the controller's sole planar observation. Distances originate at the real sensor pose."""
import math,random
from layout import SCENARIOS
SETTINGS=dict(bias_xy_radius_m=.04,bias_yaw_deg=1.,axis_sigma_m=.02,yaw_sigma_deg=.6,correlation_s=4.,
              period_s=.1,range_sigma_m=.02,missing_probability=.02,min_range=.05,max_range=12.)
def streams(seed,scenario):
    n=10_000_000+seed*10+SCENARIOS.index(scenario)
    return dict(pose=n,scan=n+1_000_000)
def wrap(x):return math.atan2(math.sin(x),math.cos(x))
def local_velocity(a,b,dt):
    dx,dy=b[0]-a[0],b[1]-a[1]
    c,s=math.cos(b[2]),math.sin(b[2])
    return [(c*dx+s*dy)/dt,(c*dy-s*dx)/dt,wrap(b[2]-a[2])/dt]
class Observations:
    def __init__(self,seed,scenario,initial):
        self.seeds=streams(seed,scenario);cfg=SETTINGS
        self.rng=random.Random(self.seeds['pose']);self.laser=random.Random(self.seeds['scan'])
        a=self.rng.uniform(-math.pi,math.pi);r=cfg['bias_xy_radius_m']
        self.bias=[r*math.cos(a),r*math.sin(a),self.rng.choice([-1,1])*math.radians(cfg['bias_yaw_deg'])]
        self.z=[0.,0.,0.];self.prev=self.pose(initial)
    def pose(self,base):
        p=[float(v)+b+d for v,b,d in zip(base,self.bias,self.z)]
        p[2]=wrap(p[2]);return p
    def step(self,base,scan):
        cfg=SETTINGS;dt=cfg['period_s'];rho=math.exp(-dt/cfg['correlation_s'])
        sigma=[cfg['axis_sigma_m']]*2+[math.radians(cfg['yaw_sigma_deg'])]
        self.z=[rho*d+math.sqrt(1-rho*rho)*s*self.rng.gauss(0.,1.) for d,s in zip(self.z,sigma)]
        p=self.pose(base);v=local_velocity(self.prev,p,dt);self.prev=p
        ranges=[];dropped=[]
        for i,r in enumerate(scan):
            drop=self.laser.random()<cfg['missing_probability']
            delta=self.laser.gauss(0.,cfg['range_sigma_m'])
            if r>=cfg['max_range'] or drop:
                if r<cfg['max_range']:dropped.append(i)
                ranges.append(cfg['max_range'])
            else:ranges.append(min(cfg['max_range'],max(cfg['min_range'],r+delta)))
        return p,v,ranges,dropped
