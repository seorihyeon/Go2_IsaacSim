from pathlib import Path
import numpy as np,json,csv
out = Path(__file__).resolve().parents[2] / "projects/isaac_go2_deepc/contact_v21"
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
def extra(a):
 point,u,F,resid,P=analyze(a)
 v=a['vel'][:,ids]
 f=a['links'][:,ids]
 anchors=a['anchors']
 va=v[:,:,None,:3]+np.cross(v[:,:,None,3:],anchors[:,:,:,:3]-(f[:,:,:3]+rot(f[:,:,3:],com))[:,:,None,:])
 friction_power=(anchors[:,:,:,3:]*va).sum(axis=(2,3))
 mech=(a['tau']*np.diff(a['q'],axis=0,prepend=a['q'][:1])).sum(1)/dt
 return point,u,F,np.vstack([np.zeros(3),resid]),P,friction_power,mech

legnames=[l.split('/')[-1][:2] for l in meta['leg_links']]
assert legnames==['FL','FR','RL','RR']
assert json.loads((out.parent/'step_v20/physics.json').read_text())==physics
assert abs(m.sum()-15.019)<.0001 and dt==.005
frames=[];summary=[]; groups=[]; series=[]
for p in sorted((out/'raw').glob('up*.npz')):
 v=int(p.stem.split('_')[2]); d=int(p.stem.split('_')[3])
 a=read(p)
 end=int(a['stop'])
 prev=np.load(out.parent/'step_v20/raw'/p.name)
 assert all(np.isfinite(x).all() for x in a.values())
 assert np.array_equal(a['links'],prev['links']) and end==int(prev['stop'])
 assert np.max(abs(a['t']-a['net_t']))<1e-4 and np.max(abs(a['n']-a['net_n']))<1e-4
 assert np.max(abs(a['anchors'][:,:,:,3:].sum(2)-a['t']))<1e-4
 point,u,F,resid,P,pfr,mech=extra(a)
 # Confirm the finite-difference motion of the material point initially at the bottom of each sphere.
 q=a['links'][:,ids,3:]
 local=rot(q[:-1]*np.array([-1,-1,-1,1]),np.stack([0*r,0*r,-r],axis=1))
 delta=np.diff(point,axis=0)+rot(q[1:],local)+np.stack([0*r,0*r,r],axis=1)
 vd=delta/dt
 speed=np.linalg.norm(u[:,:,:2],axis=2)
 T=a['t']; Z=a['n'][:,:,2]
 assert np.max(abs(T[400:end,:,2]))<.001 and np.max(abs(a['n'][400:end,:,:2]))<.001
 w=slice(560,min(860,end))
 accel=slice(400,560)
 mask=speed[w]>=.5
 still=speed[w]<=.1
 # pitch of body is immaterial to these world-frame quantities
 summary.append(dict(trial=p.stem,cmd_mps=v/100,initial_cm=d,window_s=(w.stop-w.start)*dt,identical_to_v20=True,
    robot_kg=m.sum(),mean_body_vx=(a['links'][w.stop-1,0,0]-a['links'][w.start-1,0,0])/((w.stop-w.start)*dt),
    all_feet_Fz_mean_N=Z[w].sum(1).mean(),min_Fz_N=Z[w].min(),drive_zero_load_foot_frames=(Z[400:end]<=0).sum(),
    fast_foot_samples=mask.sum(),fast_Fx_negative=(T[w,:,0][mask]<0).sum(),fast_mean_Fz=Z[w][mask].mean(),slow_mean_Fz=Z[w][still].mean(),
    fast_mean_Fx=T[w,:,0][mask].mean(),slow_mean_Fx=T[w,:,0][still].mean(),
    avg_joint_W=mech[w].mean(),avg_friction_W=pfr[w].sum(1).mean(),
    accel_impulse_Ns=F[accel,:,0].sum()*dt,accel_delta_p=P[559,0]-P[399,0],accel_v0=P[399,0]/m.sum(),accel_v1=P[559,0]/m.sum(),
    steady_impulse_Ns=F[w,:,0].sum()*dt,steady_delta_p=P[w.stop-1,0]-P[w.start-1,0],drive_max_residual_N=abs(resid[400:end]).max(),steady_max_residual_N=abs(resid[w]).max(),
    stop_max_residual_N=abs(resid[end:]).max(),foot_vx_vs_displacement_rms=np.sqrt(np.mean((vd[w.start-1:w.stop-1,:,0]-u[w,:,0])**2)),FL_RR_load_corr=np.corrcoef(Z[w].T)[0,3],FR_RL_load_corr=np.corrcoef(Z[w].T)[1,2]))
 for wname,b in [('accel',accel),('cruise',w)]:
  total=0
  for key,cond in [('slow',speed[b]<=.1),('middle',(speed[b]>.1)&(speed[b]<.5)),('fast',speed[b]>=.5)]:
   total+=cond.sum()
   groups.append(dict(trial=p.stem,phase=wname,group=key,foot_samples=cond.sum(),mean_Fz=Z[b][cond].mean(),mean_Fx=T[b,:,0][cond].mean(),mean_speed=speed[b][cond].mean(),Fx_impulse_Ns=dt*T[b,:,0][cond].sum(),est_friction_work_J=dt*pfr[b][cond].sum()))
  assert total==4*(b.stop-b.start)
 for i in range(400,len(F)):
  ts=(i-399)*dt
  phase='accel' if i<560 else ('stop' if i>=end else ('cruise' if i<860 else 'later'))
  row=dict(trial=p.stem,time_s=ts,phase=phase,cmd_mps=v/100 if i<end else 0,body_vx=a['vel'][i,0,0],com_vx=P[i,0]/m.sum(),sum_Fx=F[i,:,0].sum(),sum_Fz=Z[i].sum(),residual_max_N=abs(resid[i]).max(),joint_mech_W=mech[i],friction_W=pfr[i].sum())
  for j,l in enumerate(legnames):
   values=[Z[i,j],T[i,j,0],T[i,j,1],u[i,j,0],u[i,j,1],speed[i,j],point[i,j,2]*1000,pfr[i,j]]
   row.update(dict(zip([l+'_'+s for s in ['Fz_N','Fx_N','Fy_N','vx_mps','vy_mps','vxy_mps','gap_mm','friction_W']],values)))
  frames.append(row)
  if v==50 and d==100 and 560<=i<860:
   series.append([round(ts,3),*np.round(Z[i],3),*np.round(T[i,:,0],3),*np.round(speed[i],4),*np.round(T[i,:,1],3)])
def write(name,rows):
 with (out/name).open('w',encoding='utf-8-sig',newline='') as f:
  wr=csv.DictWriter(f,fieldnames=rows[0].keys());wr.writeheader()
  for row in rows:wr.writerow({k:round(x,7) if isinstance(x,float) else x for k,x in row.items()})
print('trial count',len(summary),'frames',len(frames))
assert len(series)==300 and len(summary)==7
write('forces.csv',frames);write('summary.csv',summary);write('groups.csv',groups)
(Path(__file__).parent/'data.json').write_text(json.dumps(series))
for k in summary[0]:
 if k in ('trial','identical_to_v20'):continue
 vals=[row[k] for row in summary if row['cmd_mps']==.5]
 print(k,round(float(min(vals)),6),round(float(max(vals)),6))
