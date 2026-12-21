"""Cross-check every governed trial with the actual command, PhysX, Navfn and optimizer logs."""
from pathlib import Path
from models import R,np,json,sha
from analyze import read_rows
from trace_io import read,candidates
from report_outcomes import outcome_flags
from stall_metrics import blocks
from freeze import check
from recovery import should_replan
from configuration import parameters
from layout import SCENARIOS,START,GOAL
import csv,math,sys,hashlib
D=R/'results'
def load(p):return json.loads(p.read_text(encoding='utf-8-sig'))
plan=load(R/'protocol.json')
def save(f,records):
    with (D/f).open('w',newline='',encoding='utf-8-sig') as out:
        w=csv.DictWriter(out,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
def assess(t):
    name=t['name'];f=D/name;src=D/(name+'_sources')
    audit=load(f/'selection_audit.json');s=audit['summary']
    a=load(f/'result.json');z=load(f/'scene_geometry.json')
    assert a['mission']=='room' and a['scenario']==t['scenario']==s['scenario'] and a['seed']==t['seed']
    assert a['mode']=='refit' and a['mission_goals']==[GOAL] and a['start_xy']==START and a['real_robot_access']==False
    assert s['family']=='piece' and s['physical_colliders']==27 and s['duplicate_optimizer_frames']==0
    assert sha(src/'effective_nav2.yaml')==plan['nav2_sha256']
    assert (src/'effective_nav2.yaml').read_text()==parameters('refit')
    ph=read_rows(f/'physics_trace.csv');r=read_rows(f/'trace.csv')
    final=math.dist([ph[-1]['x'],ph[-1]['y']],GOAL)
    assert abs(final-s['position_error_m'])<1e-8
    assert len(ph)==20*len(r)+230
    u=np.array([[v['applied_'+b] for b in ['vx','vy','wz']] for v in ph])
    assert (u[:,0]>=-.150001).all() and (u[:,0]<=.300001).all() and (abs(u[:,1])<=.200001).all() and abs(u[:,2]).max()<=.700001
    assert np.linalg.norm(u[:,:2],axis=1).max()<=.300001
    p=np.array([[v['x'],v['y']] for v in ph])
    j=np.flatnonzero(np.any(u!=0,axis=1));i=int(j[-1]) if len(j) else 0
    zero=float(np.linalg.norm(p[i:]-p[i],axis=1).max())
    assert abs(zero-s['maximum_final_zero_displacement_m'])<1e-7
    safe=not any(s[k] for k in ['envelope_violation_physics_samples','fallen_physics_samples','footprint_overlap_physics_samples'])
    tail=p[20*len(r):]
    ok=all(x['state']=='succeeded' and x['goal_distance']<=.35 and x['command_vx']==x['command_vy']==x['command_wz']==0 for x in r[-11:])
    ok=bool(ok and safe and np.linalg.norm(tail-GOAL,axis=1).max()<=.35 and len(p)-i-1>=400 and zero<=.05 and
            math.dist(tail[-1],tail[0])<.05 and math.dist(p[20*len(r)-1],p[20*(len(r)-10)-1])<.05)
    flags=outcome_flags(s['arrival_with_original_stopping_definition'],s['strict_stopping_pass'],final)
    assert flags['operational_success']==ok
    frames=audit['frames'];assert len(frames)==s['optimizer_frames'] and all(v['input_valid']==2000 for v in frames)
    assert not s['physical_amplitude_violation_samples'] and not s['normal_rate_violation_samples']
    files=sorted((D/(name+'_optimizer')).glob('*.bin.gz'),key=lambda q:int(q.stem.split('_')[1].split('.')[0]))
    assert len(files)==len(frames)
    sample=read(files[0])['arrays'];grid=candidates(sample)[:450,-1,0]
    assert [(grid<0).sum(),(grid==0).sum(),(grid>0).sum()]==[180,90,180]
    assert not any('PreferForward' in k or 'Rear' in k or 'Reverse' in k for k in sample)
    assert sample['arx_model_id'].item()==2
    hold=[x for x in r if x['test_hold']]
    assert len(hold)==(45 if t['kind']=='hold' else 0)
    assert all(x['t']-a['goal_time']<4.5-1e-7 and not any(x['command_'+b] for b in ['vx','vy','wz']) for x in hold)
    paths=load(D/(name+'_paths.json'))
    events=[]
    assert len(a['replans'])<=2
    for j,e in enumerate(a['replans']):
        idx=round(e['t']*10)-1
        before=r[idx-5:idx]
        assert len(before)==5 and all(x['state']=='aborted' and x['navigation_error_code']==105 and not any(x['command_'+b] for b in ['vx','vy','wz']) for x in before)
        assert e['goal']==GOAL and e['code']==105 and should_replan(dict(state='aborted',error_code=e['code'],ready=True),len(before),j)
        new=next((q for q in paths[int(e['paths_before']):] if q['t']>=e['t']-1.e-8 and q['points']),None)
        if new:
            assert math.dist(new['points'][-1],GOAL)<.35 and math.dist(new['points'][0],e['pose'][:2])<.35
        events.append(dict(name=name,**e,confirmed=new is not None,plan_time=None if not new else new['t'],
                           moved_1m=bool((np.linalg.norm(p[20*idx:]-e['true_pose'][:2],axis=1)>1).any())))
    u1=u.reshape(-1,3)
    b,l=blocks(r,a['goal_time'])
    return dict(name=name,scenario=t['scenario'],seed=t['seed'],kind=t['kind'],status=s['verdict'],**flags,
                seconds=s['navigation_elapsed_s'],path_m=s['path_length_m'],error_m=final,gap_m=s['min_proxy_euclidean_gap_m'],
                route=s['route_kind'],cross_y=s['primary_gate_cross_y_m'],direct_gate=s['direct_gate_passed'],
                plans=len(paths),replans=len(events),confirmed=sum(e['confirmed'] for e in events),
                reverse_s=float((u1[:,0]<-.01).sum()*.005),forward_s=float((u1[:,0]>.01).sum()*.005),
                lateral_s=float((abs(u1[:,1])>.01).sum()*.005),min_command_vx=float(u1[:,0].min()),
                body_stall_s=sum(v['translation_stall'] for v in b),longest_body_stall_s=l,
                hold_s=len(hold)*.1,phys=len(p),overlaps=s['footprint_overlap_physics_samples'],
                falls=s['fallen_physics_samples'],envelope=s['envelope_violation_physics_samples'],
                amplitude=s['physical_amplitude_violation_samples'],rate=s['normal_rate_violation_samples'],
                stop_exceptions=s['emergency_or_terminal_rate_exceptions'],stop_drift_m=zero,frames=len(frames),
                guard_stops=sum(v['status']==4 for v in frames),median_ms=s['median_compute_ms'],p95_ms=s['p95_compute_ms'],
                over100=sum(v['compute_ms']>100 for v in frames),first_bank=hashlib.sha256(candidates(sample).tobytes()).hexdigest()),events
def main(partial):
    check('results')
    assert sha(R/'layout.py')==sha(R.parent/'navigation_mppi_v5/layout.py')
    for key in ['coefficients.json','instrumented/command_core.hpp','instrumented/optimizer.cpp','instrumented/arx_weights.hpp','geometry_profiles.json','controller_contract.json']:
        assert sha(R/key)==sha(R.parent/'navigation_mode_cost_v17'/key)
    out=[];events=[]
    for t in plan['trials']:
        if partial and not (D/t['name']/'selection_audit.json').exists():continue
        d,e=assess(t);out.append(d);events.extend(e)
        print(t['name'],d['status'],d['route'],d['strict25'],*[round(float(d[z]),4) for z in ['seconds','error_m','gap_m','reverse_s','replans','median_ms']],flush=True)
    if partial:return
    assert len(out)==7
    for seed in [9871,9872]:
        test=[d for d in out if d['seed']==seed]
        assert {d['scenario'] for d in test}==set(SCENARIOS) and len(set(d['first_bank'] for d in test))==1
    save('trials.csv',out);(D/'replans.json').write_text(json.dumps(events,indent=2))
    primary=out[:6]
    summary={k:sum(r[k] for r in primary) for k in ['operational_success','strict25','phys','falls','overlaps','envelope','rate','amplitude','replans','confirmed','frames','guard_stops','over100','stop_exceptions']}
    summary.update(min_gap=min(r['gap_m'] for r in primary),median_ms=float(np.median([r['median_ms'] for r in primary])))
    print(summary);(D/'summary.json').write_text(json.dumps(summary,indent=2))
if __name__=='__main__':main('--partial' in sys.argv)
