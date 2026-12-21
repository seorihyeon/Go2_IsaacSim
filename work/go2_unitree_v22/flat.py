from pathlib import Path
import numpy as np,json,csv
out = Path(__file__).resolve().parents[2] / "projects/isaac_go2_deepc/unitree_v22"
meta=json.loads((out/'instrument.json').read_text())
physics=json.loads((out/'physics.json').read_text())
m=np.array(meta['masses'])
dt=physics['dt']
g=physics['geometry']
ids=[g['link_paths'].index(l) for l in meta['leg_links']]
sp=[next(s for s in g['shapes'] if s['link']==l) for l in meta['leg_links']]
off=np.array([np.mean(s['corners_link'],axis=0) for s in sp])
r=np.array([s['primitive_properties']['radius'] for s in sp])
com=np.array(meta['coms'])[ids,:3]
def rot(q,v):
 x=q[...,:3]
 return v+2*np.cross(x,np.cross(x,v)+q[...,3:]*v)
def read(p):
 with np.load(p) as ar:
  return {k:ar[k].astype(float) for k in ar.files}
def analyze(a):
 f=a['links'][:,ids]
 q=f[:,:,3:]
 pos=f[:,:,:3]+rot(q,off)
 point=pos.copy()
 point[:,:,2]-=r
 origin=f[:,:,:3]+rot(q,com)
 v=a['vel'][:,ids,:]
 u=v[:,:,:3]+np.cross(v[:,:,3:],point-origin)
 momentum=(a['vel'][:,:,:3]*m[None,:,None]).sum(1)
 rhs=np.diff(momentum,axis=0)/dt+[0,0,m.sum()*9.81]
 F=a['n']+a['t']
 resid=F[1:].sum(1)-rhs
 return point,u,F,resid,momentum
from score import write
legs=['FL','FR','RL','RR']
assert [l.split('/')[-1][:2] for l in meta['leg_links']]==legs
previous=out.parent/'contact_v21'
assert json.loads((previous/'instrument.json').read_text())==meta
metrics=[]; detail=[];series=[]
for name,base in [('NVIDIA',previous),('Unitree',out),('Unitree-PD',out.parent/'unitree_v22_pd')]:
 for p in sorted((base/'raw').glob('up_00_50*')):
  a=read(p)
  point,u,F,resid,P=analyze(a)
  vxy=np.linalg.norm(u[:,:,:2],axis=-1)
  w=slice(560,860)
  stop=int(a['stop'])
  assert stop>=860
  b=a['links'][:,0]
  f=a['links'][:,ids]
  rel=rot(b[:,None,3:]*np.array([-1,-1,-1,1]), f[:,:,:3]-b[:,None,:3])
  z=1000*rel[w,:,2]
  height=point[w,:,2]*1000
  T=a['t'][w];Z=a['n'][w,:,2]
  assert np.max(abs(a['t']-a['net_t']))<.0001 and np.max(abs(a['n']-a['net_n']))<.0001
  assert np.max(abs(a['anchors'][:,:,:,3:].sum(2)-a['t']))<.0001
  assert np.max(abs(T[:,:,2]))<.0001
  speed=vxy[w]
  H=np.linalg.norm(T[:,:,:2],axis=2)
  loaded=Z>1
  span=np.ptp(np.percentile(z,[5,95],axis=0),axis=0)
  dxy=b[859,:2]-b[559,:2]
  trial=dict(policy=name,id=p.stem,vx=dxy[0]/1.5,vy=dxy[1]/1.5,speed=np.linalg.norm(dxy)/1.5,
   settle_z_mm=b[399,2]*1000,foot_body_mm=np.median(span),lift_peak_mm=height.max(),drive_peak_mm=1000*point[480:stop,:,2].max(),
   loaded_pct=100*loaded.mean(),all_loaded_pct=100*loaded.all(axis=1).mean(),air_over_5mm_pct=100*(height>5).mean(),
   contact_slip_mps=speed[loaded].mean(),loaded_slip_mm_per_foot=(speed*loaded).sum(axis=0).mean()*5,
   weighted_slip_mps=(speed*Z).sum()/Z.sum(),
   Fz_total_N=Z.sum(axis=1).mean(),force_error_N=abs(resid[559:859]).max(),FL_RR=np.corrcoef(Z[:,0],Z[:,3])[0,1],FR_RL=np.corrcoef(Z[:,1],Z[:,2])[0,1],
   FL_FR=np.corrcoef(Z[:,0],Z[:,1])[0,1],RL_RR=np.corrcoef(Z[:,2],Z[:,3])[0,1])
  metrics.append(trial)
  for j,leg in enumerate(legs):
   mask=loaded[:,j]
   detail.append(dict(policy=name,id=p.stem,leg=leg,body_mm=span[j],height_peak_mm=height[:,j].max(),contact_pct=100*mask.mean(),
    avg_Fz_N=Z[:,j].mean(),max_Fz_N=Z[:,j].max(),avg_Fx_N=T[:,j,0].mean(),avg_Fy_N=T[:,j,1].mean(),avg_horizontal_N=H[:,j].mean(),peak_horizontal_N=H[:,j].max(),
    slip_mps=speed[mask,j].mean(),slip_mm=5*speed[mask,j].sum(),corr_z_Fz=np.corrcoef(z[:,j],Z[:,j])[0,1]))
  for i in range(300):
   row=dict(policy=name,id=p.stem,t=(i+161)/200)
   for j,leg in enumerate(legs):
    for k,v in zip(['Fz_N','Fx_N','Fy_N','gap_mm','body_z_mm','slip_mps'],[Z[i,j],T[i,j,0],T[i,j,1],height[i,j],z[i,j],speed[i,j]]):
     row[leg+'_'+k]=v
   series.append(row)
write(out/'flat.csv',metrics)
write(out/'feet.csv',detail)
write(out/'forces.csv',series)
for name in ['NVIDIA','Unitree','Unitree-PD']:
 print(name)
 group=[x for x in metrics if x['policy']==name]
 for k in list(group[0])[2:]:
  arr=[x[k] for x in group]
  print(k,'%.5f [%.5f, %.5f]'%(np.median(arr),min(arr),max(arr)))
 print('overall',np.median([x['body_mm'] for x in detail if x['policy']==name]))
