"""Post-evaluation audit of executed inputs, including forced stopping tail.

Added after frozen evaluation began; controller, costs, constraints, noise and
trial schedule are unchanged. Original issued-command statistics are preserved.
"""
from pathlib import Path
import json,hashlib
from collections import Counter
from trace_io import np
from analyze import read_rows
from audit_common import DELTA,LOW,HIGH,NORM
HERE=Path(__file__).resolve().parent

def applied_statistics(physics,rows):
    previous=np.zeros(3);tv=0.;count=0;normal=0;reasons=Counter();transitions=[];per_axis=np.zeros(3,int);maximum=np.zeros(3);amplitude=0
    for index,r in enumerate(physics):
        u=np.array([r['applied_'+a] for a in ['vx','vy','wz']]);d=np.abs(u-previous)
        amplitude+=int(np.any(u<LOW-2e-6) or np.any(u>HIGH+2e-6) or np.linalg.norm(u[:2])>NORM+2e-6)
        if np.any(d>1e-10):
            tv+=float(d.sum());maximum=np.maximum(maximum,d);bad=d>DELTA+2e-6
            if r['phase']!='navigation':reason='forced_'+r['phase']
            elif index//20==0:reason='initial_navigation'
            else:
                row=rows[index//20-1]
                reason=row['sync_kind']+':'+str(int(row['sync_status']))
                assert np.max(np.abs(u-[row['command_'+a] for a in ['vx','vy','wz']]))<2e-6
            if bad.any():
                count+=1;per_axis+=bad;reasons[reason]+=1;normal+=int(reason=='fresh:0')
            transitions.append(dict(physics_index=index,t=r['t'],reason=reason,previous=previous.tolist(),applied=u.tolist(),rate_violation=bool(bad.any())))
        previous=u
    return dict(total_rate_violation_samples=count,normal_rate_violation_samples=normal,
        emergency_or_terminal_rate_exceptions=count-normal,rate_exception_reasons=dict(reasons),
        rate_violation_counts_by_axis=per_axis.tolist(),max_applied_step_delta_by_axis=maximum.tolist(),
        physical_amplitude_violation_samples=amplitude,command_total_variation=tv,transitions=transitions)

def hand_checks():
    rows=[dict(sync_kind='fresh',sync_status=0,command_vx=x,command_vy=0,command_wz=0) for x in [.04,.08,.30]]
    physics=[]
    for x in [0,.04,.08]:
        base=len(physics)
        physics.extend(dict(applied_vx=x,applied_vy=0,applied_wz=0,phase='navigation',t=(base+j+1)*.005) for j in range(20))
    physics.append(dict(applied_vx=0,applied_vy=0,applied_wz=0,phase='stopping_tail',t=.305))
    assert all(abs(r['t']-(i+1)*.005)<1e-12 for i,r in enumerate(physics))
    s=applied_statistics(physics,rows)
    assert s['total_rate_violation_samples']==1 and s['normal_rate_violation_samples']==0
    assert s['rate_exception_reasons']=={'forced_stopping_tail':1}
    assert abs(s['command_total_variation']-.16)<1e-14
    assert s['max_applied_step_delta_by_axis']==[.08,0,0]
    assert not any(abs(t['applied'][0]-.30)<1e-12 for t in s['transitions'])
    return 'FORCED_TAIL_AND_UNEXECUTED_LAST_COMMAND_HAND_CHECK_PASS'
