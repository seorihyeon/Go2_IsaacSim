"""Check saved deployed C++ prediction against current offline reconstruction."""
from pathlib import Path
import sys,json
R=Path(__file__).resolve().parent;B=R.parent/'navigation_proposal_prior_v11';sys.path.insert(0,str(B))
from trace_io import read,candidates,seq,META,np
from response_numpy import rollout,load
out=[];model=load();wrong=[]
for seed in [8731,8732,8733]:
    folder=B/'results'/f'eval{seed}_prior_reverse_near_baseline_optimizer'
    for cycle in [40,70,100]:
        a=read(folder/f'cycle_{cycle}.bin.gz')['arrays'];m=dict(zip(META,a['metadata'].ravel()));h=a['physical_history'].reshape(6,9);pose=[m[k] for k in ['x','y','yaw']]
        ids=[20,22,1999];bank=candidates(a)[ids];u=bank[:,np.minimum(np.arange(30)+1,29)]
        path,state=rollout(h,u,pose,2,model);stored=np.stack([a['trajectory_'+k][ids] for k in ['x','y','yaw']],2)
        stored_state=np.stack([a['predicted_'+k][ids] for k in ['vx','vy','wz']],2)
        path_error=float(abs(path-stored).max());state_error=float(abs(state[:,:,:3]-stored_state).max())
        assert path_error<5e-5 and state_error<5e-5
        projected=seq(a,'projected');guard,_=rollout(h,np.concatenate([projected[1:],projected[-1:]]),pose,2,model)
        guard_error=float(abs(guard-a['returned_plan']).max());assert guard_error<5e-5
        incorrect,_=rollout(h,bank,pose,2,model);wrong_error=float(abs(incorrect-stored).max());wrong.append(wrong_error)
        out.append(dict(seed=seed,cycle=cycle,t=float(a['sync'].ravel()[1]),candidate_path_max_abs_error=path_error,candidate_velocity_max_abs_error=state_error,projected_plan_max_abs_error=guard_error,wrong_shift_error=wrong_error))
assert all(e>5e-5 for e in wrong),'Chosen inputs must distinguish the incorrect future-command offset'
(R/'evidence/prediction_deployment_parity.json').write_text(json.dumps(dict(passed=True,frames=out,wrong_command_offset_rejected=True,scope='Saved C++ arrays only;not physical accuracy'),indent=2),encoding='utf-8')
print('CXX_OFFLINE_PARITY_PASS',len(out),'wrong_shift_rejected',min(wrong))
