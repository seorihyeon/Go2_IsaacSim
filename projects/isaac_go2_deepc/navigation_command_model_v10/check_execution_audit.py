"""The outcome audit must reject both fake stops and commands never applied."""
import copy,json
from pathlib import Path
import verify_v10 as verifier
from verify_v10 import audit_execution,load
from trace_io import read,np
from analyze import read_rows
R=Path(__file__).resolve().parent;name='pilot8530_identified_reverse_goal_baseline';folder=R/'results'/name
rows=read_rows(folder/'trace.csv');physics=read_rows(folder/'physics_trace.csv');sync=json.loads((R/'results'/(name+'_sync.json')).read_text());results={int(r['values'][0]):r['values'] for r in sync['results']}
audit_execution(rows,physics,results);killed=[]
bad=copy.deepcopy(physics)
for r in bad:
    for a in ['vx','vy','wz']:r['applied_'+a]=0
try:audit_execution(rows,bad,results)
except AssertionError:killed.append('all_zero_actuation')
badrows=copy.deepcopy(rows)
for r in badrows:
    if r['sync_kind']=='fresh':
        r['raw_vx']+=.01;r['command_vx']+=.01
        break
try:audit_execution(badrows,physics,results)
except AssertionError:killed.append('ACK_driver_disconnect')
assert len(killed)==2
# Feed the ACTUAL verifier a self-consistent false zero output on an independently
# free-guard frame, including fake ACK/history/shift. Only false stop justification
# distinguishes it from an accepted stop; no mirrored acceptance helper is used.
path=sorted((R/'results'/(name+'_optimizer')).glob('*.gz'))[0];frame=read(path);key=int(frame['arrays']['sync'].ravel()[0]);obs=next(o for o in sync['observations'] if o['id']==key)
verifier.verify_frame(path,obs,results[key],load());original_read=verifier.read
for status in [4,5]:
    fake=copy.deepcopy(frame);a=fake['arrays'];a['selection'].ravel()[2]=status
    for prefix in ['final','next_warmstart']:
        for axis in ['vx','vy','wz']:a[prefix+'_'+axis][:]=0
    a['returned_command'][:]=0;a['history_after'][-1]=0;ack=list(results[key]);ack[2:5]=[0,0,0];ack[5]=status
    verifier.read=lambda _:fake
    try:verifier.verify_frame(path,obs,ack,load())
    except AssertionError:killed.append('false_stop_'+str(status))
    finally:verifier.read=original_read
assert len(killed)==4
(R/'evidence/execution_audit_mutations.json').write_text(json.dumps(dict(normal='pass',rejected=killed),indent=2),encoding='utf-8');print('EXECUTION_AUDIT_MUTATIONS_PASS',killed)
