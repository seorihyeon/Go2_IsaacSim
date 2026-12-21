import numpy as np,json,csv,collections,sys
from pathlib import Path
out = Path(__file__).resolve().parents[2] / "projects/isaac_go2_deepc/unitree_v22"
table=out/'trials.csv'
if 'pd' in sys.argv:
 table=out/'explicit.csv'
 out=out.parent/'unitree_v22_pd'
meta=json.loads((out/'physics.json').read_text())
assert meta['dt']==.005 and meta['policy']=='Unitree Go2 velocity v0'
g=meta['geometry']
assert g['link_paths'][8].endswith('Head_lower')
checks={s['link'].split('/')[-1]:s for s in g['shapes'] if s['primitive_type']=='Sphere'}
assert np.allclose(np.mean(checks['Head_lower']['corners_link'],axis=0),0)
assert abs(checks['Head_lower']['primitive_properties']['radius']-.047)<1e-7
for idx in range(15,19):
 s=checks[g['link_paths'][idx].split('/')[-1]]
 assert abs(s['primitive_properties']['radius']-.022)<1e-7 and np.allclose(np.mean(s['corners_link'],axis=0),[-.002,0,0])
rows=list(csv.DictReader(table.open(encoding='utf-8-sig')))
ids=[p.stem for p in (out/'raw').glob('*.npz')]
assert sorted(r['id'] for r in rows)==sorted(ids)
plan=[[r['direction'],int(r['cm']),round(float(r['v_cmd'])*100),int(r['start_cm']),int(r['yaw_deg'])] for r in rows]
(out/'executed.json').write_text(json.dumps(plan,indent=1))
checks=[]
for r in rows:
 p=out/'raw'/(r['id']+'.npz')
 with np.load(p) as z:
  f=z['links'].astype(float)
  t=int(z['stop'])
  pol=z['policy']
  assert pol.shape==(len(f)//4+1,59)
  assert np.allclose(pol[1:,35:47],pol[:-1,47:])
  assert np.allclose(np.linalg.norm(pol[:,3:6],axis=1),1,atol=1e-5)
  assert not np.any(pol[:101,6:11]) and not np.any(pol[t//4+1:,6:11])
  assert np.all(pol[101:t//4+1,6]==.5) and np.allclose(pol[101:t//4+1,7:9],0)
  phase=np.arange(101,t//4+1)*np.pi/15
  assert np.allclose(pol[101:t//4+1,9:11],np.c_[np.sin(phase),np.cos(phase)],atol=1e-5)
 assert np.all(np.isfinite(f)) and f.shape[1:]==(19,7) and len(f)==t+300
 assert np.abs(np.linalg.norm(f[:,:,3:],axis=2)-1).max()<1e-4
 down=r['direction']=='down'
 h=int(r['cm'])/100
 y=h*400
 edge=6*int(down)
 assert abs(f[0,0,0]-(edge-float(r['start_cm'])/100))<.002 and abs(f[0,0,1]-y)<.002
 assert abs(f[0,0,2]-(.5+down*h))<.002 and abs(2*np.degrees(np.arctan2(f[0,0,5],f[0,0,6]))-float(r['yaw_deg']))<.02
 feet=f[:,15:]
 qx,qy,qz,qw=feet[:,:,3:].transpose(2,0,1)
 x=feet[:,:,0]-.002*(1-2*qy**2-2*qz**2)
 z=feet[:,:,2]-.004*(qx*qz-qy*qw)-.022
 assert abs((x[-100:].min()-edge-.022)*100-float(r['foot_clearance_cm']))<.0001
 assert abs(abs(z[-100:]-(0 if down else h)).min(axis=0).max()*1000-float(r['foot_gap_mm']))<.0001
 a=f[400:,8,:3]
 nearest=np.column_stack((np.clip(a[:,0],0,6),np.clip(a[:,1],y-1.9,y+1.9),np.clip(a[:,2],-.5,h)))
 dist=np.minimum(np.linalg.norm(nearest-a,axis=1),a[:,2]) if h else a[:,2]
 gap=(dist-.047)*1000
 assert abs(gap.min()-float(r['head_gap_mm']))<.0001
 if r['status']=='pass':assert (x[-100:]>edge+.022).all() and abs(z[-100:]-(0 if down else h)).min(axis=0).max()<.015
 if r['status']=='blocked':assert x[-100:].min()<=edge+.022
 vals=dict(id=p.stem,head_near_ms=5*int((gap<=1).sum()),head_overlap_ms=5*int((gap<=0).sum()),min_gap_mm=round(gap.min(),5),flat_dx_m='',flat_peak_mm='',flat_frames='',all_four_under_1mm='')
 if h==0:
  vals.update(flat_dx_m=round(f[t-1,0,0]-f[480,0,0],6),flat_peak_mm=round(z[480:t].max()*1000,6),flat_frames=t-480,all_four_under_1mm=int((abs(z[480:t]).max(axis=1)<.001).sum()))
 checks.append(vals)
print('verified',len(checks),'expected',len(ids))
with (out/'audit.csv').open('w',newline='',encoding='utf-8-sig') as stream:
 wr=csv.DictWriter(stream,fieldnames=list(checks[0]));wr.writeheader();wr.writerows(checks)
