import json
from pathlib import Path
from trace_io import np,read,candidates,seq,softmax,META
R=Path(__file__).resolve().parent
a=R/'results/pilot8530audit_identified_reverse_goal_baseline_optimizer';matched=[];maxerr={}
for path in a.glob('cycle_*.bin.gz'):
    f=read(path);x=f['arrays'];before=x['same_snapshot_before_shadow_critic'].ravel().astype(float);after=x['critic_total'].ravel().astype(float)
    err=float(np.max(np.abs(before-after)));maxerr['critic']=max(maxerr.get('critic',0),err);np.testing.assert_allclose(before,after,atol=1e-7,rtol=0)
    m=dict(zip(META,x['metadata'].ravel()));bank=candidates(x);nom=seq(x,'nominal');gamma=sum(m['gamma']/m['std_'+axis]**2*np.sum(nom[:,j]*(bank[:,:,j]-nom[:,j]),axis=1) for j,axis in enumerate(['vx','vy','wz']))
    bw,aw=softmax(before+gamma,m['temperature']),softmax(after+gamma,m['temperature']);np.testing.assert_array_equal(bw,aw)
    np.testing.assert_array_equal(np.einsum('b,bha->ha',bw,bank),np.einsum('b,bha->ha',aw,bank));matched.append(int(x['sync'].ravel()[0]))
assert matched,'No same-snapshot audit frames'
report=dict(matched_snapshots=sorted(matched),max_output_error=maxerr,passed=True,scope='Same optimizer invocation, identical physical history,path,noise,candidate,locked costmap; primary before shadow versus restored primary after shadow',
    cross_run_attempt='Earlier separate-run comparison rejected as a parity test because planner paths were not held identical; preserved pilots are development only')
(R/'evidence/critic_shadow_parity.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print('SHADOW_CRITIC_PARITY_PASS',len(matched),maxerr)
