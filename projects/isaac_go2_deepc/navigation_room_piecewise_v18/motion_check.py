"""Check every actual grid and account for exceptional transitions to zero."""
from room_results import D,R,plan,load,save,read_rows,np,read,sys,math
def inspect(t):
    n=t['name'];f=D/n
    s=load(f/'selection_audit.json')['summary'];r=read_rows(f/'trace.csv');p=read_rows(f/'physics_trace.csv')
    t0=load(f/'result.json')['goal_time']
    u=np.array([[v['applied_'+k] for k in ('vx','vy','wz')] for v in p])
    i=np.flatnonzero((np.abs(np.diff(u,axis=0))>[.060002,.040002,.150002]).any(1))+1
    assert len(i)==s['emergency_or_terminal_rate_exceptions']
    stops=[]
    for k in i:
        assert k%20==0 and not u[k].any()
        v=r[k//20-1]
        stops.append([v['sync_kind'],int(v['sync_status']),round(v['t']-t0,2),round(v['goal_distance'],4),*np.round(u[k-1],5).tolist()])
    seen=0;available=0;first=None
    for f in sorted((D/(n+'_optimizer')).glob('cycle_*.bin.gz'),key=lambda x:int(x.name.split('_')[1].split('.')[0])):
        a=read(f)['arrays'];vx=a['candidate_vx'];grid=vx[:450,-1]
        assert vx.shape==(2000,30)
        assert ((grid<0).sum(),(grid==0).sum(),(grid>0).sum())==(180,90,180)
        assert int(a['arx_model_id'].item())==2
        choices=int((vx[:,1]<-.01).sum())
        if first is None:first=choices
        available+=int(choices>0);seen+=1
    assert seen==s['optimizer_frames']
    held=[v for v in r if v['test_hold']]
    displacement=0
    if held:
        anchor=[held[0]['x'],held[0]['y']]
        displacement=max(math.dist(anchor,[v['x'],v['y']]) for v in p if t0<=v['t']<=t0+4.5)
        assert displacement<.12
    return dict(name=n,frames=seen,first_step_reverse_candidates_at_launch=first,frames_immediate_reverse_available=available,
        min_command_vx=float(u[:,0].min()),leg_hits=s['distinct_legs_observed'],total_legs=s['total_legs'],
        exceptional_zero_steps=len(i),goal_stop_steps=sum(a[0:2]==['fresh',1] for a in stops),
        max_stop_displacement_m=s['maximum_final_zero_displacement_m'],hold_max_displacement_m=displacement,
        hold_raw_moving_ticks=sum(math.hypot(v['raw_vx'],v['raw_vy'])>.01 for v in held),stop_details=stops)
if __name__=='__main__':
    partial='--partial' in sys.argv
    rows=[]
    for t in plan['trials']:
        if partial and not (D/t['name']/'selection_audit.json').exists():continue
        if '--follow' in sys.argv:
            import time
            end=time.monotonic()+2400
            while not (D/t['name']/'selection_audit.json').exists():
                assert time.monotonic()<end,'Timed out waiting for verification'
                time.sleep(12)
            time.sleep(1)
        x=inspect(t);rows.append(x)
        print(t['name'],x['frames'],x['frames_immediate_reverse_available'],x['stop_details'],flush=True)
    if not partial:save('motion.csv',rows)
