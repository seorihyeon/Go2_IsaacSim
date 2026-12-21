"""Separate sampling, weighting, constraints, SG and actual plant response."""
from pathlib import Path
import argparse,csv,json,math
from trace_io import np,read,verify,seq,candidates,META,AXES
HERE=Path(__file__).resolve().parent

def feasible(c,m):
    return np.all((c[:,:,0]>=m['vx_min']-1e-6)&(c[:,:,0]<=m['vx_max']+1e-6)&
                  (np.abs(c[:,:,1])<=m['vy_max']+1e-6)&(np.abs(c[:,:,2])<=m['wz_max']+1e-6)&
                  (np.linalg.norm(c[:,:,:2],axis=2)<=.3+1e-6),axis=1)

def analyze(name):
    folder=HERE/'results'/name;result=json.loads((folder/'result.json').read_text(encoding='utf-8'))
    rows=list(csv.DictReader((folder/'trace.csv').open()))
    events=json.loads((HERE/'results'/(name+'_commands.json')).read_text(encoding='utf-8'))
    frames=[];failed=0
    for file in sorted((HERE/'results'/(name+'_optimizer')).glob('*.gz'),key=lambda f:int(f.stem.split('_')[1].split('.')[0])):
        f=read(file)
        if f['failed']:failed+=1;continue
        checks=verify(f);a=f['arrays'];m=checks['metadata'];offset=checks['offset']
        c=candidates(a);w=a['weights'].ravel().astype(float);cost=a['total_cost'].ravel().astype(float)
        # The last candidate command is not propagated by 1.3.14 MotionModel.
        # Use the actually returned index and 10 supported future controls.
        prefix=c[:,offset:offset+10];valid=feasible(prefix,m)
        full_valid=feasible(c,m)
        strong=(c[:,offset,0]<=-.12+1e-6)&(abs(c[:,offset,1])<=.05)&(abs(c[:,offset,2])<=.10)
        # A usable prefix must retain average rearward command and mild yaw/side.
        rear_prefix=valid&strong&(np.mean(prefix[:,:,0],axis=1)<=-.10)&(np.max(abs(prefix[:,:,1]),axis=1)<=.10)&(np.max(abs(prefix[:,:,2]),axis=1)<=.30)
        selected=int(np.argmax(np.where(rear_prefix,w,-1))) if rear_prefix.any() else None
        best=int(np.argmin(cost));returned=a['returned_command'].ravel().astype(float)
        entry=dict(cycle_id=f['cycle_id'],file=file.relative_to(HERE).as_posix(),stamp_s=f['stamp_ns']/1e9,
            start_ns=f['start_ns'],end_ns=f['end_ns'],metadata=m,
            distance=math.hypot(m['x']-m['goal_x'],m['y']-m['goal_y']),
            observed_speed_vx=m['speed_vx'],weighted=seq(a,'weighted')[offset].tolist(),
            constrained=seq(a,'constrained')[offset].tolist(),filtered=seq(a,'filtered')[offset].tolist(),returned=returned.tolist(),
            candidate_count=len(c),strong_first_count=int(strong.sum()),strong_first_mass=float(w[strong].sum()),
            valid_prefix_count=int(valid.sum()),valid_full_count=int(full_valid.sum()),rear_prefix_count=int(rear_prefix.sum()),
            rear_prefix_mass=float(w[rear_prefix].sum()),strong_cost_min=float(np.min(cost[strong])) if strong.any() else None,
            minimum_cost=float(cost[best]),best_candidate=best,best_command=c[best,offset].tolist(),best_weight=float(w[best]),
            selected_candidate=selected,selected_weight=float(w[selected]) if selected is not None else None,
            selected_command=c[selected,offset].tolist() if selected is not None else None,
            ess=checks['ess'],max_weight=checks['max_weight'],checks=checks)
        for critic in [k for k in a if k.startswith('critic_') and k!='critic_total']:
            entry.setdefault('cost_breakdown',{})[critic[7:]]=dict(best=float(a[critic].ravel()[best]),
               selected=float(a[critic].ravel()[selected]) if selected is not None else None,weighted=float(w@a[critic].ravel()))
        frames.append(entry)
    # Match every command callback against preceding optimizer completions. Only
    # monotonic, one-to-one value matches are used; repeated values remain marked.
    last_id=0
    for e in events:
        available=[f for f in frames if f['cycle_id']>last_id and f['end_ns']<=e['monotonic_ns'] and
                   e['monotonic_ns']-f['end_ns']<500_000_000 and np.max(abs(np.array(f['returned'])-e['command']))<1e-8]
        e['matching_cycles']=[f['cycle_id'] for f in available]
        if len(available)==1:
            f=available[0];last_id=f['cycle_id'];f['command_event_sequence']=e['sequence'];f['command_event_sim_t']=e['sim_t']
    by_event={f.get('command_event_sequence'):f for f in frames if 'command_event_sequence' in f}
    used=[]
    for i,r in enumerate(rows):
        f=by_event.get(int(r['command_sequence']))
        if f is None or r['state']!='active' or np.max(abs(np.array(f['returned'])-[float(r['raw_'+axis]) for axis in AXES]))>1e-8:continue
        item=dict(row_index=i,t=float(r['t']),cycle_id=f['cycle_id'],observed_vx=float(r['vx']),
                  goal_distance=float(r['goal_distance']),command=[float(r['command_'+axis]) for axis in AXES])
        before=rows[max(0,i-9):i+1]
        stalled=len(before)==10 and all(q['state']=='active' and abs(float(q['vx']))<.015 and float(q['goal_distance'])>.26 for q in before)
        item['stalled']=stalled;f['applied_row']=item;used.append(item)
    eligible=[f for f in frames if f.get('applied_row',{}).get('stalled') and f['weighted'][0]>-.12 and f['selected_candidate'] is not None]
    selected=min(eligible,key=lambda f:f['applied_row']['t']) if eligible else None
    summary=dict(directory=name,mode=result['mode'],mission=result['mission'],frames=len(frames),failed_frames=failed,
        command_callbacks=len(events),uniquely_matched_callbacks=sum(len(e['matching_cycles'])==1 for e in events),matched_applied_rows=len(used),
        stalled_applied_rows=sum(r['stalled'] for r in used),selected_branch=selected,
        max_mean_error=max(f['checks']['mean_error'] for f in frames),max_softmax_error=max(f['checks']['weight_error'] for f in frames),
        frames_data=frames,command_matches=events)
    (folder/'optimizer_analysis.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({k:v for k,v in summary.items() if k not in ['frames_data','command_matches','selected_branch']},indent=2))
    print('BRANCH',json.dumps(selected and {k:selected[k] for k in ['cycle_id','weighted','returned','selected_candidate','selected_weight','rear_prefix_mass','ess']}))
    return summary
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('name');args=p.parse_args();analyze(args.name)
