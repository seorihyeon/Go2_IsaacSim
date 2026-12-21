"""Check interactions, scalar Gaussian updates and protocol provenance against hand-derived cases."""
from models import *
from freeze import check
import imm
from collections import Counter
from events import event
def hand():
    # All source rows identical. The mixture of 0 and 2 with probabilities .75 and .25 has mean .5 and variance .75.
    # Within variance .25, slope .5, intercept .25, process variance .25 gives prediction .5 and variance .5.
    coef=np.zeros((3,3,8));coef[:,:,0]=.5;coef[:,:,7]=.25
    m=dict(root=np.zeros(3),nodes=np.array([[0,0,0,0,.125,.25,.625]]),depth=0,coef=coef,Q=np.full((3,3),.25),R=np.full(3,.5))
    s=(np.array([[.75,.25,0.]]),np.tile(np.array([0.,2.,4.])[None,:,None],(1,1,3)),np.full((1,3,3),.25),np.zeros((1,3)))
    u=np.zeros((1,3));pr,x,var,_=imm.step(s,m,u)
    np.testing.assert_allclose(x,.5);np.testing.assert_allclose(var,.5)
    np.testing.assert_allclose(pr,[[.125,.25,.625]])
    pr,x,var,_=imm.step(s,m,u,np.full((1,3),1.5))
    np.testing.assert_allclose(x,1);np.testing.assert_allclose(var,.25)
    # Residual of 2 along just x, innovation variance 1. Likelihood ratio exp(-2).
    coef[0,0,7]=2.25
    pr,x,var,_=imm.step(s,m,u,np.full((1,3),.5))
    assert abs(pr[0,0]-np.exp(-2)/(7+np.exp(-2)))<1e-12
    assert abs(x[0,0,0]-1.5)<1e-12
    # A deliberately perturbed transition or covariance must fail the reference calculation.
    for key,offset in [('Q',.05),('coef',.1)]:
        adjusted=dict(m);adjusted[key]=m[key]+offset
        assert not np.allclose(imm.step(s,adjusted,u)[2],.5)
    u=np.tile([-.12,0.,0.],(30,1));v=u.copy();v[:10]=0
    p=np.vstack([[0.,0.,0.],.1*np.cumsum(v,axis=0)])
    assert event(u,v,p,'moving')==(1.3,'moving')
    assert event(u,v,p,'stalled')==(1.,'moving')
    assert event(u,np.zeros_like(v),p*0,'moving')==(None,'stalled')
def provenance():
    check('design')
    baseline=R.parent/'navigation_arx_comparison_v14'
    baselines={k:sha(R/k) for k in ['response_model.json','coefficients.json','instrumented/response_weights_refit.hpp','configuration.py','controller_contract.json','missions.py','layout.py']}
    for k,h in baselines.items():assert sha(baseline/k)==h,k
    plan=json.loads((R/'protocol.json').read_text())
    old=json.loads((baseline/'protocol.json').read_text())
    assert plan['nav2_sha256']==old['nav2_sha256']
    train=json.loads((V/'data_protocol.json').read_text())['episodes']
    fit=json.loads((R.parent/'navigation_imm_comparison_v16'/'evidence/fit_imm.json').read_text())
    assert len(train)==len(fit['episodes'])==91
    for e,q in zip(train,fit['episodes']):assert sha(e['path'])==q['sha256'] and e['name']==q['name']
    fresh=set(plan['command_seeds'])|{r['seed'] for r in plan['trials']}
    legacy=[e for e in train if 'seed' not in e]
    assert len(legacy)==17 and all(e['origin']=='v12_posthoc_goal_free_development_r1_only' for e in legacy)
    fingerprint=lambda e:hashlib.sha256(np.float32(e['commands']).tobytes()).hexdigest()
    a={fingerprint(e) for e in json.loads((R/'data_protocol.json').read_text())['episodes']}
    assert len(a)==12 and not a.intersection(fingerprint(e) for e in train)
    assert not fresh.intersection(set(e['seed'] for e in train if 'seed' in e)|set(old['command_seeds'])|{r['seed'] for r in old['trials']})
    v16=R.parent/'navigation_imm_comparison_v16'
    same={}
    for key in list(baselines)+['imm.json','imm.py','instrumented/imm.hpp','instrumented/imm_weights.hpp','instrumented/arx_weights.hpp','instrumented/selection_runtime.hpp','instrumented/critic_manager.cpp','instrumented/noise_generator.cpp','run_navigation.py','collect_response.py','stall_metrics.py','report_outcomes.py','settings.py']:
        assert sha(v16/key)==sha(R/key),key
        same[key]=sha(v16/key)
    prev=json.loads((v16/'protocol.json').read_text())
    assert plan['nav2_sha256']==prev['nav2_sha256']
    assert not fresh.intersection(set(prev['command_seeds'])|{e['seed'] for e in prev['trials']})
    assert not a.intersection(fingerprint(e) for e in json.loads((v16/'data_protocol.json').read_text())['episodes'])
    out=dict(identical_to_v16=same,identical_to_v14=baselines,episodes=Counter(e['split'] for e in train),new_seeds=sorted(fresh),nav2_sha256=plan['nav2_sha256'],hand_cases='passed')
    (R/'evidence/design.json').write_text(json.dumps(out,indent=2));print(out['episodes'],out['new_seeds'])
if __name__=='__main__':hand();provenance()
