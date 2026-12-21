"""Posthoc diagnosis from direct physical poses; no controller fitting/tuning."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import sys,json,csv,math,hashlib,html
R=Path(__file__).resolve().parent;B=R.parent/'navigation_proposal_prior_v11';sys.path.insert(0,str(B))
from response_numpy import np,load,infer,rollout
model=load();protocol=json.loads((R/'protocol.json').read_text());secondary=json.loads((R/'ablation_protocol.json').read_text())
cases=protocol['cases']+[dict(c,world='components') for c in secondary['cases']]
def rows(path):return [{k:float(v) for k,v in r.items()} for r in csv.DictReader(path.open(encoding='utf-8'))]
def history(rr,k):return np.array([[r[x] for x in ['vx','vy','wz','roll','pitch','height','applied_vx','applied_vy','applied_wz']] for r in rr[k-5:k+1]])
def stats(v):
    a=np.asarray(v,float);return dict(n=len(a),median=float(np.median(a)) if len(a) else None,min=float(np.min(a)) if len(a) else None,max=float(np.max(a)) if len(a) else None)
def model_windows(rr,start=3.,end=None):
    out=[]
    for k in range(5,len(rr)-30,10):
        if rr[k]['t']<start or (end is not None and rr[k+30]['t']>end):continue
        h=history(rr,k);u=np.array([[r['applied_'+a] for a in ['vx','vy','wz']] for r in rr[k+1:k+31]])
        pose=np.array([rr[k][a] for a in ['x','y','yaw']]);truth=np.array([[r[a] for a in ['x','y','yaw']] for r in rr[k+1:k+31]])
        pred,s=rollout(h,u,pose,2,model);one=infer(h[None],u[:1],model)[0]
        actual_v=np.array([[r[a] for a in ['vx','vy','wz']] for r in rr[k+1:k+31]])
        out.append(dict(t=rr[k]['t'],command_mean=u.mean(0).tolist(),actual_mean_body=actual_v.mean(0).tolist(),actual_mean_planar_speed=float(np.linalg.norm(actual_v[:,:2],axis=1).mean()),pred_mean_body=s[:,:3].mean(0).tolist(),
                        actual_endpoint=truth[-1].tolist(),pred_endpoint=pred[-1].tolist(),xy3_m=float(np.linalg.norm(pred[-1,:2]-truth[-1,:2])),
                        actual_displacement3_m=float(np.linalg.norm(truth[-1,:2]-pose[:2])),pred_displacement3_m=float(np.linalg.norm(pred[-1,:2]-pose[:2])),
                        one_step_vx_error=float(one[0]-actual_v[0,0])))
    return out
results=[];all_audits=[]
for case in cases:
    folder=R/'results'/case['world']/case['name'];rr=rows(folder/'trace.csv');d=np.load(folder/'physics.npz');a=d['values'];commands=np.asarray(case['commands'],np.float32)
    assert len(rr)==len(commands) and len(a)==20*len(rr)
    assert np.array_equal(d['commands'],commands)
    assert np.array_equal(a[:,7:10].astype(np.float32),np.repeat(commands,20,axis=0))
    ends=a[19::20];starts=np.concatenate([d['initial_pose'][None],ends[:-1,1:4]],0)
    delta=ends[:,1:4]-starts;delta[:,2]=(delta[:,2]+np.pi)%(2*np.pi)-np.pi
    expected=np.column_stack([np.cos(ends[:,3])*delta[:,0]+np.sin(ends[:,3])*delta[:,1],-np.sin(ends[:,3])*delta[:,0]+np.cos(ends[:,3])*delta[:,1],delta[:,2]])/.1
    got=np.array([[r[k] for k in ['vx','vy','wz']] for r in rr]);assert np.max(abs(expected-got))<1e-10
    metadata=json.loads((folder.parent/'collision_geometry.json').read_text());links=d['links'];root=links[:,metadata['root_link_index']]
    assert np.max(abs(root[:,:2]-a[:,1:3]))<1e-5 and np.max(abs(root[:,2]-a[:,4]))<1e-5
    stable=(a[:,0]>9)&(a[:,0]<=15) if case['kind']=='constant' else (a[:,0]>8)&(a[:,0]<=12)
    feet=[i for i,name in enumerate(metadata['link_paths']) if name.endswith('_foot')];assert len(feet)==4
    rel=links[stable][:,feet,:3]-root[stable,None,:3];q=-root[stable,None,3:6];w=root[stable,None,6:7]
    foot=rel+2*np.cross(q,np.cross(q,rel)+w*rel)
    foot_rms=float(np.sqrt(np.mean((foot-foot.mean(0))**2)))
    steady=[r for r in rr if (9<r['t']<=15 if case['kind']=='constant' else 8<r['t']<=12)]
    wins=model_windows(rr,start=6.,end=15. if case['kind']=='constant' else len(rr)*.1-2.3)
    out={k:v for k,v in case.items() if k!='commands'}
    out.update(samples=len(rr),physics_samples=len(a),steady_mean_body_vx=float(np.mean([r['vx'] for r in steady])),
               steady_mean_body_vy=float(np.mean([r['vy'] for r in steady])),steady_mean_body_wz=float(np.mean([r['wz'] for r in steady])),
               steady_mean_planar_speed=float(np.mean([np.hypot(r['vx'],r['vy']) for r in steady])),
               steady_mean_command_vx=float(np.mean([r['applied_vx'] for r in steady])),
               steady_body_displacement_m=float(np.linalg.norm(np.array([steady[-1]['x']-steady[0]['x'],steady[-1]['y']-steady[0]['y']]))),
               relative_foot_motion_rms_m=foot_rms,min_proxy_clearance=float(a[:,10].min()),
               fallen_samples=int(np.sum((abs(a[:,5])>.8)|(abs(a[:,6])>.8)|(a[:,4]<.1))),
               model_xy3_m=stats([w['xy3_m'] for w in wins]),windows=wins)
    if case['kind']=='replay':
        source=list(csv.DictReader(Path(case['source']).open(encoding='utf-8')))
        original=np.array([[float(r[x]) for x in ['x','y']] for r in source]);replayed=np.array([[r['x'],r['y']] for r in rr[:len(source)]])
        out['replay_vs_original_xy_m']=stats(np.linalg.norm(original-replayed,axis=1))
    results.append(out);all_audits.append(dict(world=case['world'],case=case['name'],input_arrays_exact=True,velocity_from_physics_exact=True,root_links_match=True))
parent=[]
for mode in ['original','identified','prior']:
    for seed in [8731,8732,8733]:
        name=f'eval{seed}_{mode}_reverse_near_baseline';source=B/'results'/name/'trace.csv'
        # Read numeric fields only; preserve the exact interval alignment of v11.
        rr0=list(csv.DictReader(source.open(encoding='utf-8')));keys=['t','x','y','yaw','vx','vy','wz','roll','pitch','height','applied_vx','applied_vy','applied_wz']
        rr=[{k:float(r[k]) for k in keys} for r in rr0]
        wins=model_windows(rr,start=6.)
        wins=[w for w in wins if all(r['sync_kind']=='fresh' for r in rr0[round(w['t']/.1)-1:round(w['t']/.1)+30])]
        parent.append(dict(trial=name,mode=mode,seed=seed,windows=wins))
# Read-only source preservation check, not a claim of rehashing the entire 6.3GB parent.
for name,digest in protocol['source_sha256'].items():
    path=R/'probe.py' if name=='new_probe.py' else B/name
    assert hashlib.sha256(path.read_bytes()).hexdigest()==digest,name
for name,digest in protocol['sdk_source_sha256'].items():assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==digest,name
assert hashlib.sha256((R/'probe_ablation.py').read_bytes()).hexdigest()==secondary['probe_sha256']
allout=dict(trials=results,parent_near_trials=parent,audits=all_audits,source_preservation=True,
    caution='Diagnostic steady windows and model windows are posthoc; repeated resets do not randomize physical plants; no model/controller retraining')
(R/'results/diagnosis.json').write_text(json.dumps(allout,indent=2),encoding='utf-8')
with (R/'results/steady_response.csv').open('w',newline='',encoding='utf-8-sig') as f:
    fields=['world','name','kind','target_vx','steady_mean_command_vx','steady_mean_body_vx','steady_mean_body_vy','steady_mean_body_wz','steady_mean_planar_speed','steady_body_displacement_m','relative_foot_motion_rms_m','min_proxy_clearance','fallen_samples']
    writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');writer.writeheader();writer.writerows(results)
print('DIAGNOSIS_AUDITED',len(results),sum(r['physics_samples'] for r in results))
for r in results:print(r['world'],r['name'],'u',round(r['steady_mean_command_vx'],4),'body',round(r['steady_mean_body_vx'],4),'planar',round(r['steady_mean_planar_speed'],4),'NN3',r['model_xy3_m']['median'])
