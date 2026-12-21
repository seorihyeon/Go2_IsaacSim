"""Raw-array/ACK/actual PhysX checks, independent of C++ controller helpers."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import argparse,json,math
from collections import Counter
from trace_io import np,read,seq,candidates,META,softmax,constrain,sg
from audit_common import input_mask,project,footprint_bounds,free_pose,DELTA,LOW,HIGH,NORM
from response_numpy import rollout,load,model as choose_model
from analyze import analyze,read_rows
from actuation_audit import applied_statistics
R=Path(__file__).resolve().parent
C_MODES=json.loads((R/'controller_contract.json').read_text())['modes']
C_MODES_BY_ID={value['raw_id']:value for value in C_MODES.values()}
def close(a,b,tol=5e-6):np.testing.assert_allclose(a,b,atol=tol,rtol=2e-5)
def guard_trajectory(u,h,pose,v,method,model=None):
    commands=np.concatenate([u[1:],u[-1:]])
    if method>0:return rollout(h,commands,pose,method,model if method==2 else None)[0]
    x,y,yaw=pose;v=np.array(v,float);path=[]
    for u in commands:
        v=np.clip(u,v-DELTA,v+DELTA);c,s=math.cos(yaw),math.sin(yaw);x+=.1*(c*v[0]-s*v[1]);y+=.1*(s*v[0]+c*v[1]);yaw+=.1*v[2];path.append([x,y,yaw])
    return np.array(path)
def proposed_subset(a,previous,indices,sampler_policy=0):
    nominal=seq(a,'nominal');raw=candidates(a,'sampled');result=[]
    for i in indices:
        out=np.zeros_like(nominal);out[0]=previous;e=np.zeros(3)
        for j in range(1,30):
            if sampler_policy and i<1000:
                targets=[[-.15,0,0],[-.145,0,0],[-.14,0,0],[-.13,0,0],[0,-.2,0],[0,.2,0],[-.15,-.2,0],[-.15,.2,0],[-.15,-.16,0],[-.15,.16,0],[.15,0,0],[.3,0,0],[.15,-.2,0],[.15,.2,0],[.3,-.2,0],[.3,.2,0],[0,0,-.7],[0,0,.7],[0,0,0],[.075,0,0]]
                out[j]=targets[i%20] if j<=[6,12,18,24,29][(i//20)%5] else [0,0,0]
            elif not sampler_policy and i<450:
                k=i%45;out[j]=[[-.15,-.075,0,.15,.3][k%5],[-.2,0,.2][(k//5)%3],[-.7,0,.7][k//15]]
            else:e=.9*e+math.sqrt(.19)*(raw[i,j]-nominal[j]);out[j]=nominal[j]+e
        result.append(project(out,previous,1))
    return np.array(result)
def verify_frame(path,obs,res,model,expected_raw):
    f=read(path);a=f['arrays'];m=dict(zip(META,a['metadata'].ravel()));method=int(a['selection'].ravel()[0]);status=int(a['selection'].ravel()[2]);assert int(m['shift'])==1
    assert int(a['sync'].ravel()[0])==obs['id']==int(res[0]);assert f['stamp_ns']==round(obs['t']*1e9)
    close(a['sync'].ravel()[4:7],obs['applied']);close(a['history_before'][-1],obs['applied'])
    h=np.array(obs['history']);close(a['physical_history'].reshape(6,9),h);close(h[-1,:3],obs['velocity']);close(h[-1,6:],obs['applied'])
    close([m['x'],m['y'],m['yaw']],obs['pose']);velocity=np.where(np.abs(obs['velocity'])>.001,obs['velocity'],0.)
    close([m['speed_vx'],m['speed_vy'],m['speed_wz']],velocity);close(res[9:12],velocity);assert obs['costmap_stamp']>=obs['t']-1e-8
    bank=candidates(a);nom=seq(a,'nominal');critic=a['critic_total'].ravel().astype(float);cost=a['total_cost'].ravel().astype(float);assert bank.shape==(2000,30,3) and np.isfinite(cost).all()
    critic_sum=sum(v.ravel().astype(float) for k,v in a.items() if k.startswith('critic_') and k!='critic_total')
    if int(a['arx_model_id'].item())==5:
        import mode_paths
        critic_sum=mode_paths.expected(a)
    close(critic_sum,critic,.0005)
    gamma=sum(m['gamma']/m['std_'+axis]**2*np.sum(nom[:,k]*(bank[:,:,k]-nom[:,k]),axis=1) for k,axis in enumerate(['vx','vy','wz']))
    contract=C_MODES_BY_ID[expected_raw];assert method==contract['body_id'];close(a['model_contract'].ravel(),[contract[k] for k in ['model_policy','sampler_policy','selection_policy']])
    close(a['score_policy'].ravel(),[expected_raw,contract['body_id'],contract['score_policy'],1/2000])
    legacy=a['legacy_total_cost'].ravel().astype(float);close(critic+gamma,legacy,.0005)
    np.testing.assert_array_equal(a['same_bank_legacy_policy_cost'].ravel(),legacy)
    np.testing.assert_array_equal(a['same_bank_prior_policy_cost'].ravel(),critic)
    close(a['legacy_cross_score'].ravel(),legacy-critic,.0005)
    # Exact restored float32 critic base, not cancellation after subtracting gamma.
    np.testing.assert_array_equal(cost,critic if contract['score_policy']==1 else legacy)
    weights=softmax(cost,m['temperature']);close(weights,a['weights'].ravel(),2e-5)
    weighted=np.einsum('b,bha->ha',a['weights'].ravel().astype(float),bank);close(weighted,seq(a,'weighted'))
    constrained=constrain(weighted,m);close(constrained,seq(a,'constrained'))
    selected=int(a['candidate_selection'].ravel()[0]);assert int(a['candidate_selection'].ravel()[2])==contract['selection_policy']
    if contract['selection_policy']:
        g=a['map_geometry'].ravel().astype(float);geometry=[g[0]+g[1],g[2]+g[3],g[4]+g[5]];bounds=footprint_bounds()
        feasible_mask=input_mask(bank,obs['applied'],1);expected_index=-1
        if status!=5 and free_pose(*obs['pose'],a['costmap'],geometry,bounds):
            for i in np.argsort(cost,kind='stable'):
                if not feasible_mask[i] or not np.isfinite(cost[i]):continue
                path_i=guard_trajectory(bank[i],h,obs['pose'],velocity,method,model)
                if all(free_pose(*p,a['costmap'],geometry,bounds) for p in path_i):expected_index=int(i);break
        assert selected==expected_index,(selected,expected_index)
        filtered=bank[selected] if selected>=0 else np.zeros_like(constrained)
    else:
        assert selected==-1;filtered=sg(constrained,a['history_before'])
    close(filtered,seq(a,'post_sg'))
    projected=project(filtered,obs['applied'],1);close(projected,seq(a,'projected'))
    if contract['selection_policy'] and selected>=0:close(projected,bank[selected],2e-6)
    mask=input_mask(bank,obs['applied'],1);assert np.array_equal(mask,a['input_mask'].ravel().astype(bool));assert int(mask.sum())==int(a['selection'].ravel()[1])
    indices=list(range(100))+[999,1000,1999] if contract['sampler_policy'] else [0,5,22,44,449,450,1999]
    if selected>=0:indices=sorted(set(indices+[selected]))
    if method>0:
        assert mask.all();close(nom[0],obs['applied']);close(bank[indices],proposed_subset(a,obs['applied'],indices,contract['sampler_policy']))
        if contract['sampler_policy']:np.testing.assert_array_equal(bank[:1000],np.tile(bank[:100],(10,1,1)))
        if not contract['sampler_policy']:
            np.testing.assert_array_equal(bank[:450],np.tile(bank[:45],(10,1,1)))
        path2,states=rollout(h,bank[indices][:,np.minimum(np.arange(30)+1,29)],obs['pose'],method,model)
        predicted=np.stack([a['predicted_'+axis][indices] for axis in ['vx','vy','wz']],2);close(states[:,:,:3],predicted,5e-5)
        primarypath=np.stack([a['trajectory_'+k][indices] for k in ['x','y','yaw']],2);close(path2,primarypath,5e-5)
        shadow,_=rollout(h,bank[indices][:,np.minimum(np.arange(30)+1,29)],obs['pose'],3-method,model)
        close(shadow[:,-1],a['same_bank_other_endpoint'][indices],5e-5)
    if model is not None and 'nodes' in model:
        import imm
        if int(a['arx_model_id'].item())==5:
            mode_paths.audit(a,indices,h,bank[indices][:,np.minimum(np.arange(30)+1,29)],obs['pose'],model)
        prob=imm.init(h[None],model)[0][0]
        close(a['imm_probs'].ravel(),prob,5e-5)
        assert np.all(prob>=0) and abs(prob.sum()-1)<1e-10
    path3=guard_trajectory(projected,h,obs['pose'],velocity,method,model);close(path3,a['returned_plan'],5e-5)
    shadow=guard_trajectory(projected,h,obs['pose'],velocity,1 if method==2 else 2,load(0));close(shadow,a['returned_plan_other_model'],5e-5)
    g=a['map_geometry'].ravel().astype(float);geometry=[g[0]+g[1],g[2]+g[3],g[4]+g[5]];bounds=footprint_bounds()
    valid=free_pose(*obs['pose'],a['costmap'],geometry,bounds) and all(free_pose(*p,a['costmap'],geometry,bounds) for p in path3)
    assert valid==bool(a['selection'].ravel()[4]);expected=projected if status==0 else np.zeros_like(projected)
    if status==0:assert valid and input_mask(expected[None],obs['applied'],1)[0]
    elif status==4:assert not valid,'Guard passed but controller stopped as invalid'
    elif status==6:assert contract['selection_policy'] and selected<0
    elif status==5:pass
    else:raise AssertionError('Primary critic failure requires separate investigation before accepting this trial')
    final=seq(a,'final');close(final,expected);close(final[1],a['returned_command'].ravel());close(res[2:5],final[1]);assert int(res[5])==status
    close(a['history_after'],np.concatenate([a['history_before'][1:],final[1:2]]));close(seq(a,'next_warmstart'),np.concatenate([final[1:],final[-1:]]))
    # Retrospective whole-bank model disagreement; physical performance is assessed separately.
    endpoints=np.stack([a['trajectory_'+k][:,-1] for k in ['x','y','yaw']],1)
    other=a.get('same_bank_other_endpoint');gap=float(np.median(np.linalg.norm(endpoints[:,:2]-other[:,:2],axis=1))) if other is not None else None
    return dict(id=obs['id'],t=obs['t'],method=method,status=status,input_valid=int(mask.sum()),compute_ms=(f['end_ns']-f['start_ns'])/1e6,
        primary_generate_ms=float(a['primary_generate_ms'].ravel()[0]),ess=float(1/(weights@weights)),max_weight=float(weights.max()),
        guard_disagreement=bool(a['selection'].ravel()[4]!=a['selection'].ravel()[5]),same_bank_median_endpoint_gap_m=gap,
        same_bank_critic_gap_median=float(np.median(np.abs(critic-a['same_bank_other_critic'].ravel()))) if other is not None else None,
        noise_hash=[int(v) for v in a['noise_hash'].ravel()],returned_command=res[2:5],predicted_endpoint=path3[-1].tolist())
def verify_trial(folder,physical=True):
    name=folder.name;record=json.loads((R/'results'/(name+'_sync.json')).read_text());obs={o['id']:o for o in record['observations']};res={int(r['values'][0]):r['values'] for r in record['results']}
    assert len(obs)==len(record['observations']) and len(res)==len(record['results']) and not record['duplicate_results']
    files=sorted((R/'results'/(name+'_optimizer')).glob('cycle_*.bin.gz'),key=lambda p:int(p.name.split('_')[1].split('.')[0]));mode=json.loads((folder/'result.json').read_text())['mode'];family=name.split('_')[1];model=choose_model(family);metrics=[]
    rows=read_rows(folder/'trace.csv')
    physics=read_rows(folder/'physics_trace.csv')
    audit_execution(rows,physics,res)
    for o in obs.values():
        k=o['id']-1;hist=[]
        close(o['pose'],[rows[k][s] for s in ('est_x','est_y','est_yaw')],1e-8)
        close(o['velocity'],[rows[k][s] for s in ('odom_vx','odom_vy','odom_wz')],1e-8)
        for index in range(max(0,k-5),k+1):
            r=rows[index];hist.append([r[x] for x in ['odom_vx','odom_vy','odom_wz','roll','pitch','height','applied_vx','applied_vy','applied_wz']])
        hist=[hist[0]]*(6-len(hist))+hist;close(hist,o['history'])
    for path in files:
        arrays=read(path)['arrays'];assert int(arrays['arx_model_id'].item())==['arx','poly','piece','mlp','imm','branch'].index(family);key=int(arrays['sync'].ravel()[0]);expected_raw=C_MODES[json.loads((folder/'result.json').read_text())['mode']]['raw_id'];metrics.append(verify_frame(path,obs[key],res[key],model,expected_raw))
    keys=[m['id'] for m in metrics];assert keys==sorted(set(keys));assert set(keys)=={k for k,v in res.items() if int(v[5]) in [0,4,5,6]}
    for e in record['probe_events']:assert e['results_before']==e['results_after']
    summary=analyze(folder) if physical else dict(directory=name)
    physicalstats=applied_statistics(physics,rows);assert physicalstats['normal_rate_violation_samples']==0 and physicalstats['physical_amplitude_violation_samples']==0
    physicalstats.pop('transitions');summary.update(physicalstats)
    summary.update(family=family,mode=json.loads((folder/'result.json').read_text())['mode'],seed=json.loads((folder/'result.json').read_text())['seed'],optimizer_frames=len(metrics),statuses=dict(Counter(m['status'] for m in metrics)),
        duplicate_optimizer_frames=0,probe_events=record['probe_events'],median_input_valid=float(np.median([m['input_valid'] for m in metrics])),
        median_compute_ms=float(np.median([m['compute_ms'] for m in metrics])),p95_compute_ms=float(np.quantile([m['compute_ms'] for m in metrics],.95)),
        median_primary_generate_ms=float(np.median([m['primary_generate_ms'] for m in metrics])),guard_model_disagreement_frames=sum(m['guard_disagreement'] for m in metrics))
    (folder/'selection_audit.json').write_text(json.dumps(dict(summary=summary,frames=metrics),indent=2),encoding='utf-8');print('VERIFIED_V19',name,json.dumps(summary),flush=True);return summary
def audit_execution(rows,physics,results):
    assert len(physics)>=20*len(rows)
    for i,row in enumerate(rows):
        command=np.array([row['command_'+a] for a in ['vx','vy','wz']]);raw=np.array([row['raw_'+a] for a in ['vx','vy','wz']]);close(command,np.zeros(3) if row['test_hold'] else raw,1e-7)
        if row['sync_kind']=='fresh':
            assert int(row['sync_observation_id'])==i+1;close(raw,results[i+1][2:5],1e-7)
        applied=np.zeros(3) if i==0 else np.array([rows[i-1]['command_'+a] for a in ['vx','vy','wz']])
        close([row['applied_'+a] for a in ['vx','vy','wz']],applied,1e-7)
        block=physics[20*i:20*(i+1)];assert all(p['phase']=='navigation' for p in block)
        close([[p['applied_'+a] for a in ['vx','vy','wz']] for p in block],np.broadcast_to(applied,(20,3)),1e-7)
        close([row[k] for k in ['t','x','y','yaw','roll','pitch','height']],[block[-1][k] for k in ['t','x','y','yaw','roll','pitch','height']],1e-7)
        if i:
            before=rows[i-1];dx,dy=row['x']-before['x'],row['y']-before['y'];c,s=math.cos(row['yaw']),math.sin(row['yaw']);dyaw=math.atan2(math.sin(row['yaw']-before['yaw']),math.cos(row['yaw']-before['yaw']))
            close([row['vx'],row['vy'],row['wz']],[(c*dx+s*dy)/.1,(-s*dx+c*dy)/.1,dyaw/.1],1e-7)
    for p in physics[20*len(rows):]:close([p['applied_'+a] for a in ['vx','vy','wz']],[0,0,0],1e-7)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--label',required=True);p.add_argument('--skip-physical',action='store_true');args=p.parse_args()
    folders=sorted(f for f in (R/'results').glob(args.label+'*') if (f/'trace.csv').exists());assert folders
    for folder in folders:verify_trial(folder,not args.skip_physical)
