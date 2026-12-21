"""Independent equations and raw ACK/physics checks; no controller helper imports."""
from pathlib import Path
import argparse,csv,json,math
from collections import Counter
from trace_io import read,seq,candidates,softmax,constrain,sg,META,np
from analyze import analyze,polygon,clip_rect,area,read_rows
HERE=Path(__file__).resolve().parent
C=json.loads((HERE/'controller_contract.json').read_text())
LOW=np.array([-C['reverse'],-C['lateral'],-C['yaw']]);HIGH=np.array([C['forward'],C['lateral'],C['yaw']])
DELTA=C['dt']*np.array([C['ax'],C['ay'],C['az']]);NORM=C['planar_norm']
profile=json.loads((HERE/'geometry_profiles.json').read_text())

def close(a,b,tol=4e-6):np.testing.assert_allclose(a,b,atol=tol,rtol=2e-5)

def input_mask(bank,previous,offset):
    finite=np.isfinite(bank).all(axis=(1,2))
    cap=((bank>=LOW-1e-6)&(bank<=HIGH+1e-6)).all(axis=(1,2))
    norm=(np.linalg.norm(bank[:,:,:2],axis=2)<=NORM+1e-6).all(axis=1)
    diffs=np.diff(np.concatenate([np.broadcast_to(previous,(len(bank),1,3)),bank[:,offset:]],axis=1),axis=1)
    rate=(np.abs(diffs)<=DELTA+1e-6).all(axis=(1,2))
    return finite&cap&norm&rate

def project(u,previous,offset):
    def amplitude(v):
        v=np.clip(v,LOW,HIGH);v[:2]*=min(1.,NORM/max(1e-20,np.linalg.norm(v[:2])));return v
    out=np.array(u,float).copy();previous=amplitude(np.array(previous,float).copy())
    for j in range(len(out)):
        v=amplitude(out[j])
        if j>=offset:
            v=np.clip(v,np.maximum(LOW,previous-DELTA),np.minimum(HIGH,previous+DELTA))
            if np.linalg.norm(v[:2])>NORM:
                # Independent monotone bisection on the segment from prior input.
                lo,hi=0.,1.
                for _ in range(52):
                    mid=(lo+hi)/2
                    if np.linalg.norm(previous[:2]+mid*(v[:2]-previous[:2]))<=NORM:lo=mid
                    else:hi=mid
                v[:2]=previous[:2]+lo*(v[:2]-previous[:2])
            previous=v.copy()
        out[j]=v
    return out

def footprint_bounds():
    # Read the canonical geometry data, rather than parse generated C++ output.
    p=profile['measured'] if 'measured' in profile else profile['profiles']['measured']
    b=np.array(p['bounds'],float);pad=p['padding_m'];return b+[-pad,pad,-pad,pad]

def free_pose(x,y,yaw,grid,geometry,bounds):
    ox,oy,res=geometry;poly=polygon(x,y,yaw,bounds)
    lo=np.min(poly,axis=0);hi=np.max(poly,axis=0)
    lower=np.floor((lo-[ox,oy])/res).astype(int);upper=np.floor((hi-[ox,oy])/res).astype(int)
    if min(lower)<0 or upper[0]>=grid.shape[1] or upper[1]>=grid.shape[0]:return False
    sub=grid[lower[1]:upper[1]+1,lower[0]:upper[0]+1]
    # Polygon clipping is independent of C++'s rectangle SAT implementation.
    for row,col in np.argwhere(sub>=254):
        xx=ox+(col+lower[0])*res;yy=oy+(row+lower[1])*res
        if clip_rect(poly,[xx,xx+res,yy,yy+res]):return False
    return True

def free_rollout(u,pose,velocity,grid,geometry,bounds,offset=0):
    x,y,yaw=pose;v=np.array(velocity,float)
    if not free_pose(x,y,yaw,grid,geometry,bounds):return False
    commands=list(u[offset:])
    for target in commands:
        if target is not None:v=np.clip(target,v-DELTA,v+DELTA)
        c,s=math.cos(yaw),math.sin(yaw)
        x+=C['dt']*(c*v[0]-s*v[1]);y+=C['dt']*(s*v[0]+c*v[1]);yaw+=C['dt']*v[2]
        if not free_pose(x,y,yaw,grid,geometry,bounds):return False
    return True

def verify_frame(path,observation,result,bounds):
    f=read(path);a=f['arrays'];m=dict(zip(META,a['metadata'].ravel()));offset=int(m['shift']);assert offset==1
    sync=a['sync'].ravel();key=int(sync[0]);assert key==observation['id']==int(result[0])
    assert f['stamp_ns']==round(observation['t']*1e9)
    close(sync[1],observation['t']);close(sync[4:7],observation['applied']);assert observation['costmap_stamp']>=observation['t']-1e-8
    close([m['x'],m['y'],m['yaw']],observation['pose'])
    velocity=np.where(np.abs(observation['velocity'])>.001,observation['velocity'],0.)
    close([m['speed_vx'],m['speed_vy'],m['speed_wz']],velocity);close(result[9:12],velocity)
    close(result[12:15],observation['applied']);close(a['history_before'][-1],observation['applied'])
    bank=candidates(a);nominal=seq(a,'nominal');cost=a['total_cost'].ravel().astype(float)
    assert bank.shape==(C['candidates'],C['horizon'],3) and np.isfinite(cost).all()
    critic=a['critic_total'].ravel().astype(float)
    critic_sum=sum(v.ravel().astype(float) for k,v in a.items() if k.startswith('critic_') and k!='critic_total')
    gamma=sum(m['gamma']/m['std_'+axis]**2*np.sum(nominal[:,j]*(bank[:,:,j]-nominal[:,j]),axis=1) for j,axis in enumerate(['vx','vy','wz']))
    np.testing.assert_allclose(critic_sum,critic,atol=4e-4,rtol=3e-5)
    np.testing.assert_allclose(critic+gamma,cost,atol=4e-4,rtol=3e-5)
    weights=softmax(cost,m['temperature']);close(weights,a['weights'].ravel(),2e-5)
    weighted=np.einsum('b,bha->ha',a['weights'].ravel().astype(float),bank);close(weighted,seq(a,'weighted'))
    limited=constrain(seq(a,'weighted'),m);close(limited,seq(a,'constrained'))
    close(sg(limited,a['history_before']),seq(a,'shadow_pre_0'))
    eligible=input_mask(bank,observation['applied'],offset);selection=a['selection'].ravel()
    assert int(eligible.sum())==int(selection[2])
    caps=((bank>=LOW-1e-6)&(bank<=HIGH+1e-6)).all(axis=(1,2))
    norms=(np.linalg.norm(bank[:,:,:2],axis=2)<=NORM+1e-6).all(axis=1)
    first_rate=(np.abs(bank[:,offset]-observation['applied'])<=DELTA+1e-6).all(axis=1)
    suffix_rate=(np.abs(np.diff(bank[:,offset:],axis=1))<=DELTA+1e-6).all(axis=(1,2))
    mask_diagnostics=dict(component_caps=int(caps.sum()),planar_norm=int(norms.sum()),first_rate=int(first_rate.sum()),
        future_rate=int(suffix_rate.sum()),caps_norm=int((caps&norms).sum()),
        caps_norm_first_rate=int((caps&norms&first_rate).sum()),all_input=int(eligible.sum()))
    geom=a['map_geometry'].ravel().astype(float);geometry=[geom[0]+geom[1],geom[2]+geom[3],geom[4]+geom[5]]
    for i in np.flatnonzero(eligible):
        eligible[i]=free_rollout(bank[i],observation['pose'],velocity,a['costmap'],geometry,bounds,offset=offset)
    assert np.array_equal(eligible,a['valid_mask'].ravel().astype(bool)),('collision mask',path)
    assert int(eligible.sum())==int(selection[3])
    best=int(np.flatnonzero(eligible)[np.argmin(cost[eligible])]) if eligible.any() else -1
    assert best==int(selection[1]);masked=np.zeros(len(cost))
    if best>=0:
        masked[eligible]=softmax(cost[eligible],m['temperature'])
        close(seq(a,'shadow_pre_1'),np.einsum('b,bha->ha',masked,bank))
        close(seq(a,'shadow_pre_2'),bank[best],1e-7)
    close(masked,a['valid_weights'].ravel(),1e-7)
    for mode in range(3):
        pre=seq(a,'shadow_pre_'+str(mode));final=seq(a,'shadow_final_'+str(mode));status=int(selection[4+mode])
        if status in [2,4,5]:assert np.max(np.abs(final))==0
        else:
            assert status==0
            expected=project(pre,observation['applied'],offset);close(final,expected)
            assert free_rollout(final,observation['pose'],velocity,a['costmap'],geometry,bounds,offset=offset)
            assert input_mask(final[None],observation['applied'],offset)[0]
            if mode>0:close(pre,final,2e-6)
    method=int(selection[0]);final=seq(a,'final');close(final,seq(a,'shadow_final_'+str(method)),1e-7)
    close(final[offset],a['returned_command'].ravel(),1e-7);close(final[offset],result[2:5],1e-7)
    assert int(result[5])==int(selection[4+method])
    close(a['history_after'],np.concatenate([a['history_before'][1:],final[offset:offset+1]]))
    close(seq(a,'next_warmstart'),np.concatenate([final[1:],final[-1:]]),1e-7)
    return dict(id=key,t=observation['t'],method=method,valid=int(eligible.sum()),best=best,status=int(result[5]),
        mask_diagnostics=mask_diagnostics,
        feasible_original_softmax_mass=float(weights[eligible].sum()),
        masked_ess=float(1/np.sum(masked**2)) if eligible.any() else 0.,
        minimum_total_cost=float(cost.min()),minimum_feasible_cost=float(cost[best]) if best>=0 else None,
        compute_ms=(f['end_ns']-f['start_ns'])/1e6,noise_generation=int(sync[3]),
        noise_hash=[int(v) for v in a['noise_hash'].ravel()] if 'noise_hash' in a else None,
        pre=[seq(a,'shadow_pre_'+str(mode))[offset].tolist() for mode in range(3)],
        final=[seq(a,'shadow_final_'+str(mode))[offset].tolist() for mode in range(3)])

def verify_trial(folder,physical=True):
    name=folder.name;sync=json.loads((HERE/'results'/(name+'_sync.json')).read_text())
    observations={o['id']:o for o in sync['observations']};results={int(r['values'][0]):r['values'] for r in sync['results']}
    assert len(observations)==len(sync['observations']) and len(results)==len(sync['results']) and not sync['duplicate_results']
    paths=list((HERE/'results'/(name+'_optimizer')).glob('cycle_*.bin.gz'));paths.sort(key=lambda p:int(p.stem.split('_')[1].split('.')[0]))
    b=footprint_bounds();metrics=[]
    for path in paths:
        key=int(read(path)['arrays']['sync'].ravel()[0]);metrics.append(verify_frame(path,observations[key],results[key],b))
    keys=[m['id'] for m in metrics];assert len(set(keys))==len(keys) and keys==sorted(keys)
    assert set(keys)=={k for k,v in results.items() if int(v[5]) in [0,2,4,5]}
    assert all(int(v[5]) in [0,1,2,4,5] for v in results.values())
    for event in sync['probe_events']:assert event['results_before']==event['results_after']
    rows=read_rows(folder/'trace.csv');rate_emergency=0;rate_reasons=Counter();command_tv=0.
    for index,row in enumerate(rows):
        if row['sync_kind']=='fresh':
            assert int(row['sync_observation_id'])==index+1
            result=results[index+1];close([row['raw_vx'],row['raw_vy'],row['raw_wz']],result[2:5],1e-7)
        issued=np.array([row['command_'+a] for a in ['vx','vy','wz']]);applied=np.array([row['applied_'+a] for a in ['vx','vy','wz']])
        close(issued,[row['raw_'+a] for a in ['vx','vy','wz']],1e-7)
        command_tv+=float(np.abs(issued-applied).sum())
        violation=bool(np.any(np.abs(issued-applied)>DELTA+2e-6))
        if row['sync_kind']=='fresh' and row['sync_status']==0:assert not violation
        else:
            rate_emergency+=int(violation)
            if violation:rate_reasons[row['sync_kind']+':'+str(int(row['sync_status']))]+=1
    summary=analyze(folder) if physical else dict(directory=name)
    timing=[m['compute_ms'] for m in metrics]
    summary.update(seed=json.loads((folder/'result.json').read_text())['seed'],optimizer_frames=len(metrics),accepted_observations=len(observations),
        duplicate_optimizer_frames=0,probe_events=sync['probe_events'],statuses=dict(Counter(m['status'] for m in metrics)),
        zero_candidate_frames=sum(m['valid']==0 for m in metrics),median_valid_candidates=float(np.median([m['valid'] for m in metrics])),
        median_compute_ms=float(np.median(timing)),p95_compute_ms=float(np.percentile(timing,95)),max_compute_ms=max(timing),
        normal_rate_violation_samples=0,total_rate_violation_samples=rate_emergency,
        emergency_or_terminal_rate_exceptions=rate_emergency,rate_exception_reasons=dict(rate_reasons),command_total_variation=command_tv)
    (folder/'selection_audit.json').write_text(json.dumps(dict(summary=summary,frames=metrics),indent=2),encoding='utf-8')
    print('VERIFIED',name,summary['optimizer_frames'],summary.get('verdict'),flush=True);return summary

def hand_checks():
    grid=np.zeros((40,40));grid[20,20]=254;geom=[-2.,-2.,.1];bounds=[-.5,.5,-.3,.3]
    assert not free_pose(0.,0.,0.,grid,geom,bounds), 'occupied cell entirely inside body'
    assert not free_pose(-.5,0.,0.,grid,geom,bounds), 'exact boundary contact is rejected'
    assert free_pose(-.5001,0.,0.,grid,geom,bounds), 'positive gap is free'
    assert not free_pose(-.4999,0.,0.,grid,geom,bounds), 'positive overlap is rejected'
    u=np.zeros((1,30,3));u[0,1:,0]=-.12
    assert not input_mask(u,[0,0,0],1)[0], 'first executed step uses actual prior command'
    assert input_mask(u,[-.12,0,0],1)[0]
    assert np.allclose(project(np.full((30,3),.5),[0,0,0],1)[1],[.06,.04,.15],atol=1e-14)

if __name__=='__main__':
    hand_checks()
    p=argparse.ArgumentParser();p.add_argument('--label',required=True);p.add_argument('--skip-physical',action='store_true');args=p.parse_args()
    folders=sorted(p for p in (HERE/'results').glob(args.label+'*') if (p/'trace.csv').exists())
    assert folders
    summaries=[verify_trial(f,not args.skip_physical) for f in folders]
    (HERE/'results'/(args.label+'_verification.json')).write_text(json.dumps(summaries,indent=2),encoding='utf-8')
