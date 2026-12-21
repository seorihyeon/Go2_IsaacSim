"""Post-evaluation same-bank scoring/output diagnostics and actual setting check."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import json,re,math
from trace_io import read,np,candidates,seq,META,softmax,constrain,sg
from audit_common import project
from configuration import parameters
R=Path(__file__).resolve().parent;p=json.loads((R/'protocol.json').read_text());out=[];settings_checked=0
contracts=json.loads((R/'controller_contract.json').read_text())['modes']
mapping={'dt':'model_dt','temperature':'temperature','gamma':'gamma','ax_max':'ax_max','ax_min':'ax_min','ay_max':'ay_max','ay_min':'ay_min','az_max':'az_max','vx_min':'vx_min','vx_max':'vx_max','vy_max':'vy_max','wz_max':'wz_max','std_vx':'vx_std','std_vy':'vy_std','std_wz':'wz_std'}
for t in p['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";yaml=parameters(t['mode']);expected={}
    for field,key in mapping.items():
        match=re.findall(r'^\s*'+re.escape(key)+r':\s*([-+.0-9]+)\s*$',yaml,re.M);assert len(match)==1,(key,match);expected[field]=float(match[0])
    records=[]
    for file in sorted((R/'results'/(name+'_optimizer')).glob('*.gz'),key=lambda f:int(f.name.split('_')[1].split('.')[0])):
        f=read(file);a=f['arrays'];m=dict(zip(META,a['metadata'].ravel()))
        for field,value in expected.items():assert abs(float(m[field])-value)<5e-7,(name,field,m[field],value)
        contract=contracts[t['mode']];target=a['critic_total'] if contract['score_policy']==1 else a['legacy_total_cost']
        assert memoryview(a['total_cost']).tobytes()==memoryview(target).tobytes(),('Raw float32 byte equality',name,file.name)
        settings_checked+=1
        if t['mode']=='original':continue
        bank=candidates(a);critic=a['critic_total'].ravel().astype(float);legacy=a['legacy_total_cost'].ravel().astype(float);nom=seq(a,'nominal');previous=a['sync'].ravel()[4:7]
        best=int(np.argmin(critic));oldbest=int(np.argmin(legacy));cw,lw=softmax(critic,m['temperature']),softmax(legacy,m['temperature']);commands={};stages={}
        for label,weight in [('critic_only',cw),('legacy_cross',lw)]:
            mean=np.einsum('b,bha->ha',weight,bank);limited=constrain(mean,m);filtered=sg(limited,a['history_before']);u=project(filtered,previous,1);commands[label]=u[1].tolist()
            stages[label]=dict(weighted_command=mean[1].tolist(),constrained_command=limited[1].tolist(),post_sg_command=filtered[1].tolist(),projected_pre_guard_command=u[1].tolist(),weighted_candidate_endpoint=[float(weight@a['trajectory_'+axis][:,-1]) for axis in ['x','y','yaw']])
        reverse=np.arange(20,450,45);actual=a['returned_command'].ravel().astype(float)
        records.append(dict(id=int(a['sync'].ravel()[0]),t=float(a['sync'].ravel()[1]),body_velocity_thresholded=[float(m['speed_'+axis]) for axis in ['vx','vy','wz']],raw_body_velocity=a['physical_history'].reshape(6,9)[-1,:3].astype(float).tolist(),previous_applied_command=previous.astype(float).tolist(),actual_command=actual.tolist(),
            best_critic_index=best,best_legacy_index=oldbest,ranking_changed=best!=oldbest,
            pure_reverse_critic_rank=int(np.sum(critic<critic[20]))+1,pure_reverse_legacy_rank=int(np.sum(legacy<legacy[20]))+1,
            pure_reverse_mass_critic=float(cw[reverse].sum()),pure_reverse_mass_legacy=float(lw[reverse].sum()),
            primitive_mass_critic=float(cw[:450].sum()),primitive_mass_legacy=float(lw[:450].sum()),
            critic_cost_best=float(critic[best]),critic_cost_legacy_winner=float(critic[oldbest]),
            total_legacy_at_critic_winner=float(legacy[best]),total_legacy_best=float(legacy[oldbest]),
            pure_reverse_critic_cost=float(critic[20]),pure_reverse_legacy_total=float(legacy[20]),
            actual_output_status=int(a['selection'].ravel()[2]),
            selected_policy_projected_plan_pre_guard_endpoint=a['returned_plan'][-1].astype(float).tolist(),
            counterfactual_commands_pre_guard=commands,
            counterfactual_stage_commands=stages,
            warning='Same saved bank and state; alternative score commands are BEFORE model collision guard,not executed interventions or closed-loop guarantees'))
    if records:out.append(dict(trial=name,mode=t['mode'],mission=t['mission'],seed=t['seed'],frames=records))
(R/'results/score_diagnostics.json').write_text(json.dumps(dict(trials=out,settings_frames_checked=settings_checked,actual_settings_match_effective_yaml=True,all_primary_cost_float32_bytes_match_policy=True,
    definitions='45 primitive types repeated10 preserve empirical slot mass;both modes use NNbody2;only cost weighting differs on each saved bank;primitive20 targets(-.15,0,0) with an initial slew ramp from previous command,not guaranteed pure reverse body motion'),indent=2),encoding='utf-8');print('SCORE_DIAGNOSTICS_AND_SETTINGS_PASS',len(out),settings_checked)
