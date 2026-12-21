"""Same saved v10 NN bank; change score/output stages only, audit actual verifier."""
from pathlib import Path
import copy,json
from trace_io import read,np,seq,candidates,META,softmax,constrain,sg
from audit_common import project,free_pose,footprint_bounds
import verify_v11 as verifier
from response_numpy import load
R=Path(__file__).resolve().parent;BASE=R.parent/'navigation_command_model_v10';name='eval8621_identified_reverse_near_baseline'
files=list((BASE/'results'/(name+'_optimizer')).glob('*.gz'));path=min(files,key=lambda p:abs(float(read(p)['arrays']['sync'].ravel()[1])-7.));frame=read(path);key=int(frame['arrays']['sync'].ravel()[0]);record=json.loads((BASE/'results'/(name+'_sync.json')).read_text());obs=next(o for o in record['observations'] if o['id']==key);ack=next(r['values'] for r in record['results'] if int(r['values'][0])==key);model=load();original=verifier.read
def setseq(a,prefix,value):
    for k,axis in enumerate(['vx','vy','wz']):a[prefix+'_'+axis]=np.array(value[:,k],dtype='f')[None]
def fixture(raw):
    f=copy.deepcopy(frame);a=f['arrays'];critic=a['critic_total'].copy();legacy=a['total_cost'].copy();a['legacy_total_cost']=legacy.copy();a['legacy_cross_score']=legacy-critic
    a['same_bank_legacy_policy_cost']=legacy.copy();a['same_bank_prior_policy_cost']=critic.copy();a['score_policy']=np.array([[raw,2,int(raw==3),1/2000]],dtype='f');a['total_cost']=critic.copy() if raw==3 else legacy.copy()
    if raw==2:return f,list(ack)
    m=dict(zip(META,a['metadata'].ravel()));w=softmax(a['total_cost'].ravel(),float(m['temperature']));a['weights']=w.astype('f')[None]
    weighted=np.einsum('b,bha->ha',a['weights'].ravel().astype(float),candidates(a));limited=constrain(weighted,m);filtered=sg(limited,a['history_before']);output=project(filtered,obs['applied'],1)
    for prefix,value in [('weighted',weighted),('constrained',limited),('post_sg',filtered),('projected',output)]:setseq(a,prefix,value)
    v=np.where(np.abs(obs['velocity'])>.001,obs['velocity'],0.);primary=verifier.guard_trajectory(output,obs['history'],obs['pose'],v,2);other=verifier.guard_trajectory(output,obs['history'],obs['pose'],v,1)
    a['returned_plan']=primary.astype('f');a['returned_plan_other_model']=other.astype('f');g=a['map_geometry'].ravel().astype(float);geom=[g[0]+g[1],g[2]+g[3],g[4]+g[5]];b=footprint_bounds()
    valid=free_pose(*obs['pose'],a['costmap'],geom,b) and all(free_pose(*p,a['costmap'],geom,b) for p in primary)
    a['selection'].ravel()[2]=0 if valid else 4;a['selection'].ravel()[4]=valid
    a['selection'].ravel()[5]=free_pose(*obs['pose'],a['costmap'],geom,b) and all(free_pose(*p,a['costmap'],geom,b) for p in other)
    if not valid:output[:]=0
    setseq(a,'final',output);a['returned_command']=output[1].astype('f')[None];a['history_after']=np.concatenate([a['history_before'][1:],output[1:2]]).astype('f');setseq(a,'next_warmstart',np.concatenate([output[1:],output[-1:]]))
    result=list(ack);result[2:5]=output[1].tolist();result[5]=0 if valid else 4;return f,result
out=[];correct={}
for raw in [2,3]:
    f,res=fixture(raw);verifier.read=lambda _:f;result=verifier.verify_frame(path,obs,res,model,raw);correct[raw]=(f,res);out.append(dict(raw=raw,passed=True,returned=res[2:5],status=res[5],cost_rank=int(np.argmin(f['arrays']['total_cost']))))
for mutation_name,raw in [('prior_retains_cross',3),('legacy_loses_cross',2),('prior_uses_follower',3)]:
    f,res=copy.deepcopy(correct[raw]);a=f['arrays']
    if mutation_name=='prior_uses_follower':a['selection'].ravel()[0]=1;a['score_policy'].ravel()[1]=1
    else:a['total_cost']=(a['legacy_total_cost'] if raw==3 else a['critic_total']).copy()
    verifier.read=lambda _:f;rejected=False
    try:verifier.verify_frame(path,obs,res,model,raw)
    except AssertionError:rejected=True
    assert rejected,mutation_name;out.append(dict(mutation=mutation_name,rejected=True))
verifier.read=original
before,after=correct[2][0]['arrays'],correct[3][0]['arrays']
for k in ['nominal_vx','nominal_vy','nominal_wz','sampled_vx','sampled_vy','sampled_wz','candidate_vx','candidate_vy','candidate_wz','predicted_vx','predicted_vy','predicted_wz','trajectory_x','trajectory_y','trajectory_yaw','critic_total']:
    np.testing.assert_array_equal(before[k],after[k])
(R/'evidence/same_snapshot_policy_audit.json').write_text(json.dumps(dict(parent_case=name,observation_id=key,checks=out,same_bank_model_critic_exact=True,scope='Offline saved-state score/output/guard replay; no closed-loop success claim'),indent=2),encoding='utf-8')
print('SAME_SNAPSHOT_POLICY_AND_VERIFIER_MUTATIONS_PASS',out)
