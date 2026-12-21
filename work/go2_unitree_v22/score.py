from pathlib import Path
import numpy as np, json,csv,sys,collections
out = Path(__file__).resolve().parents[2] / "projects/isaac_go2_deepc/unitree_v22"
meta=json.loads((out/'physics.json').read_text())
geom=meta['geometry']
feet=[s for s in geom['shapes'] if '_foot/' in s['path']]
assert len(feet)==4 and all(s['primitive_type']=='Sphere' for s in feet)
centers=np.array([np.mean(s['corners_link'],axis=0) for s in feet])
radii=np.array([s['primitive_properties']['radius'] for s in feet])
def load(p):
    with np.load(p) as f:
        poses=f['links'].astype(float)
        stop=int(f['stop'])
    root=poses[:,geom['root_link_index']]
    fs=poses[:,[s['link_index'] for s in feet]]
    q=fs[:,:,3:6]
    xyz=fs[:,:,:3]+centers+2*np.cross(q,np.cross(q,centers)+fs[:,:,6:7]*centers)
    return root,xyz,stop,poses[:,8,:3]
def score(p):
    dr,h,v,d,a=p.stem.split('_')
    h,v,d,a=map(int,[h,v,d,a])
    edge=0 if dr=='up' else 6
    start,end=(0,h/100) if dr=='up' else (h/100,0)
    b,f,stop,head=load(p)
    dt=meta['dt']
    n=round(2/dt)
    last=slice(-round(.5/dt),None)
    assert len(b)-stop==round(1.5/dt)
    tilt=np.degrees(np.arccos(np.clip(1-2*(b[:,3]**2+b[:,4]**2),-1,1)))
    foot=f[:,:,0]-edge-radii
    gap=f[:,:,2]-end-radii
    near=np.abs(gap[last]).min(axis=0).max()
    drift=np.linalg.norm(b[last,:2]-b[-1,:2],axis=1).max()
    margin=foot[last].min()
    peak=tilt[n:].max()
    assert 0.15<b[n-1,2]-start<0.4 and tilt[n-1]<10 and (f[n-1,:,0]<edge).all()
    status='pass'
    if peak>=60:status='tip'
    elif abs(f[n:,:,1]-h*4).max()>=1.85:status='lateral'
    elif margin<=0:status='blocked'
    elif tilt[last].max()>10 or abs(b[last,2]-end-(b[n-1,2]-start)).max()>.055 or drift>.05 or near>.015:status='unstable'
    sgn=1 if dr=='up' else -1
    hdist=np.maximum(0,-sgn*(head[n:,0]-edge))
    vdist=np.maximum(0,head[n:,2]-h*.01)
    head_gap=min(head[n:,2].min(),np.hypot(hdist,vdist).min())-.047
    speed=(b[n+round(.4/dt)-1,0]-b[n-1,0])/.4
    yaw=np.abs(np.degrees(np.arctan2(2*(b[:,6]*b[:,5]+b[:,3]*b[:,4]),1-2*(b[:,4]**2+b[:,5]**2))))
    lateral=abs(b[n:,1]-h*4).max()
    line_ok=int(status=='pass' and lateral<=.25 and head_gap>.001)
    return dict(z_settle_cm=100*(b[n-1,2]-start),id=p.stem,direction=dr,cm=h,v_cmd=v/100,start_cm=d,yaw_deg=a,status=status,tilt_max_deg=peak,tilt_stop_deg=tilt[last].max(),foot_clearance_cm=margin*100,foot_gap_mm=near*1000,drift_cm=drift*100,body_x_cm=(b[-1,0]-edge)*100,z_final_cm=(b[-1,2]-end)*100,first_400ms_mps=speed,straight=line_ok,head_gap_mm=head_gap*1000,yaw_peak_deg=yaw[n:].max(),drive_s=(stop-n)*dt,y_max_cm=abs(b[n:,1]-h*4).max()*100)
def write(path,rows):
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        for r in rows:writer.writerow({k:round(x,7) if isinstance(x,float) else x for k,x in r.items()})
def report():
    prev=out.parent/'step_v20'
    orig=json.loads((prev/'physics.json').read_text())
    for k in ['geometry','dt','surface_m']:assert meta[k]==orig[k]
    assert geom['link_paths'][8].endswith('Head_lower')
    with (prev/'trials.csv').open(encoding='utf-8-sig') as f:
        old={r['id']:r for r in csv.DictReader(f) if float(r['v_cmd'])==.5 and int(r['yaw_deg'])==0}
    assert len(old)==90
    for key,row in old.items():
        r=score(prev/'raw'/(key+'.npz'))
        assert r['status']==row['status'] and r['straight']==int(row['straight']) and abs(float(row['head_gap_mm'])-r['head_gap_mm'])<1e-5
    rows=[score(p) for p in sorted((out/'raw').glob('*.npz'))]
    for r in rows:
        b=old.get(r['id'],{})
        r['nv_status']=b.get('status','')
        r['nv_straight']=b.get('straight','')
    write(out/'trials.csv',rows)
    print('Total',len(rows),'matched',sum(bool(r['nv_status']) for r in rows))
    for dr in ['up','down']:
        grp=[r for r in rows if r['direction']==dr]
        for h in sorted({r['cm'] for r in grp}):
            x=[r for r in grp if r['cm']==h]
            print(dr,h,' '.join(str(r['start_cm'])+('+' if r['straight'] else r['status'][0]) for r in x), 'max tilt %0.1f y %0.1f min head %0.1f'%(max(r['tilt_max_deg'] for r in x),max(r['y_max_cm'] for r in x),min(r['head_gap_mm'] for r in x)))
if __name__=='__main__':report()
