"""Paired condition checks, safety, outcome and timing. --partial for live monitoring."""
from models import *
from analyze import read_rows
from report_outcomes import outcome_flags
from trace_io import candidates,read,META
from stall_metrics import blocks
from freeze import check
import sys,csv,re,math
P=json.loads((R/'protocol.json').read_text());results=R/'results'
goals=['reverse_near','reverse_goal','lateral_goal']
def write_csv(path,rows):
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def check_raw(t,raw,folder):
    name=t['name'];s=raw['summary'];frames=raw['frames']
    assert s['family']==t['arm'] and s['seed']==t['seed'] and s['mission']==t['mission']
    assert len(frames)==s['optimizer_frames']>0
    assert s['normal_rate_violation_samples']==s['physical_amplitude_violation_samples']==0
    assert s['physical_colliders']==27
    sim=json.loads((folder/'result.json').read_text())
    src=results/(name+'_sources')
    check('summary',src)
    assert sha(src/'effective_nav2.yaml')==P['nav2_sha256']
    truth=read_rows(folder/'physics_trace.csv')
    pos=np.array([[r['x'],r['y']] for r in truth])
    err=float(np.linalg.norm(pos[-1]-sim['goal_xy']))
    assert abs(err-s['position_error_m'])<1e-9
    rows=read_rows(folder/'trace.csv')
    cmd=np.array([[r['applied_'+a] for a in ('vx','vy','wz')] for r in truth])
    nonzero=np.flatnonzero(np.any(cmd!=0,axis=1));i=nonzero[-1] if len(nonzero) else 0
    ex=float(np.linalg.norm(pos[i:]-pos[i],axis=1).max())
    assert abs(ex-s['maximum_final_zero_displacement_m'])<1e-8
    stop=bool(ex<=.05) if len(pos)-i-1>=400 else None
    assert stop==s['strict_stopping_pass']
    flags=outcome_flags(s['arrival_with_original_stopping_definition'],stop,err)
    tail=pos[len(rows)*20:]
    ok=all(r['state']=='succeeded' and r['goal_distance']<=.35 and r['command_vx']==r['command_vy']==r['command_wz']==0 for r in rows[-11:])
    ok=ok and np.linalg.norm(pos[len(rows)*20-1]-pos[(len(rows)-10)*20-1])<.05 and np.linalg.norm(tail[-1]-tail[0])<.05
    ok=ok and np.linalg.norm(tail-sim['goal_xy'],axis=1).max()<=.35 and stop and not any(s[f] for f in ['fallen_physics_samples','footprint_overlap_physics_samples','envelope_violation_physics_samples'])
    assert bool(ok)==flags['operational_success']
    trial_blocks,longest=blocks(rows,sim['goal_time'])
    d=dict(name=name,model=t['arm'],mission=t['mission'],seed=t['seed'],lane=t['lane'],verdict=s['verdict'],**flags,final_m=err,
           navigation_s=s['navigation_elapsed_s'],path_m=s['path_length_m'],stop_max_m=ex,stop_duration_s=s['final_zero_duration_s'],
           body_stall_s=sum(b['translation_stall'] for b in trial_blocks),progress_stall_s=sum(b['progress_stall'] for b in trial_blocks),longest_body_stall_s=longest,
           collision_samples=s['footprint_overlap_physics_samples'],fall_samples=s['fallen_physics_samples'],envelope_samples=s['envelope_violation_physics_samples'],
           rate_errors=s['normal_rate_violation_samples'],magnitude_errors=s['physical_amplitude_violation_samples'],zero_exceptions=s['emergency_or_terminal_rate_exceptions'],
           n_phys=len(truth),frames=len(frames),median_ms=s['median_compute_ms'],p95_ms=s['p95_compute_ms'],proposal_rollout_ms=s['median_primary_generate_ms'],
           over100=sum(f['compute_ms']>100 for f in frames),initial_noise='-'.join(map(str,frames[0]['noise_hash'])))
    first=min((results/(name+'_optimizer')).glob('cycle_*.gz'),key=lambda p:int(p.name.split('_')[1].split('.')[0]))
    a=read(first)['arrays']
    d['bank']=hashlib.sha256(candidates(a).tobytes()).hexdigest()
    d['scene']=sha(folder/'scene_geometry.json')
    d['initial']=hashlib.sha256(a['physical_history'].tobytes()).hexdigest()
    return d,trial_blocks
def reduce_group(rows):
    def stat(col,filt=lambda x:True):
        vals=[r[col] for r in rows if filt(r)]
        return dict(med=float(np.median(vals)),low=min(vals),high=max(vals)) if vals else None
    data=dict(count=len(rows),final=stat('final_m'),time=stat('navigation_s',lambda r:r['operational_success']),
              core=stat('median_ms'),p95=stat('p95_ms'),generate=stat('proposal_rollout_ms'))
    for key in ['operational_success','strict25','body_stall_s','progress_stall_s','n_phys','frames','over100','collision_samples','fall_samples','envelope_samples','zero_exceptions','rate_errors','magnitude_errors']:
        data[key]=sum(r[key] for r in rows)
    return data
def aggregate(partial=False):
    check('summary')
    rows=[];stalls={}
    for t in P['trials']:
        folder=results/t['name'];a=folder/'selection_audit.json'
        if not a.exists() and partial:continue
        d,b=check_raw(t,json.loads(a.read_text()),folder);rows.append(d);stalls[d['name']]=b
        if partial:print(d['seed'],d['mission'],d['model'],d['verdict'],round(d['final_m'],4),round(d['navigation_s'],1),d['strict25'],d['body_stall_s'],round(d['median_ms'],1))
    if partial:return
    assert len(rows)==36
    assert len(set(r['initial_noise'] for r in rows))==3
    for seed in sorted(set(r['seed'] for r in rows)):
        for g in goals:
            group=[r for r in rows if r['seed']==seed and r['mission']==g]
            assert sorted(r['model'] for r in group)==sorted(names)
            for key in ['initial_noise','bank','scene','initial']:assert len({r[key] for r in group})==1,(seed,g,key)
    write_csv(results/'trials.csv',rows)
    (results/'stall_blocks.json').write_text(json.dumps(stalls,indent=2))
    summary={n:{g:reduce_group([r for r in rows if r['model']==n and (g=='all' or r['mission']==g)]) for g in goals+['all']} for n in names}
    (results/'summary.json').write_text(json.dumps(summary,indent=2))
    for n in names:print(n,summary[n]['all'])
if __name__=='__main__':aggregate('--partial' in sys.argv)
