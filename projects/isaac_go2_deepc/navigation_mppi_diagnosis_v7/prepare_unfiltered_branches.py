"""Supplementary six arms isolate SG from the bounded weighted sequence.

Added after seeing primary branches, uniformly at all same six frozen states.
No new state/candidate or controller tuning is selected from replay outcomes.
"""
from pathlib import Path
import json,hashlib
from trace_io import read,seq,np
from control import shape
HERE=Path(__file__).resolve().parent
jobs=json.loads((HERE/'results/branch_jobs.json').read_text())
assert len(jobs['jobs'])==18 and not (HERE/'branch_extension_protocol.json').exists()
extra=[];audits=[]
for job in jobs['jobs']:
    if not job['name'].endswith('_mean'):continue
    original=json.loads((HERE/job['spec']).read_text());a=read(HERE/original['source_frame'])['arrays'];offset=original['initial_command_is_at_executed_offset']
    raw=seq(a,'constrained')[offset:offset+10];applied=np.array([shape(u.tolist(),job['mode']) for u in raw])
    name=job['name'][:-5]+'_unfiltered_mean';spec=HERE/'results'/('branch_spec_'+name+'.json')
    value=dict(original,arm='unfiltered_mean',commands=applied.tolist(),unshaped_commands=raw.tolist(),
               max_shaping_change=float(np.max(abs(applied-raw))))
    spec.write_text(json.dumps(value,indent=2)+'\n',encoding='utf-8')
    extra.append(dict(job,name=name,spec=spec.relative_to(HERE).as_posix(),role='supplementary_sg_isolation'))
    delta=seq(a,'constrained')[offset:offset+10]-seq(a,'weighted')[offset:offset+10]
    audits.append(dict(source=original['source'],max_weighted_to_constrained_prefix_delta_by_axis=np.max(abs(delta),axis=0).tolist(),
                       first_delta=delta[0].tolist(),max_shaping_change=value['max_shaping_change']))
assert len(extra)==6
protocol=dict(date='2026-12-11',role='Post-primary exploratory diagnostic supplement, not part of originally frozen18 arms',
    reason='Separate native response of weighted+constrained sequence from SG-filtered mean at all same six predetermined states',
    unchanged='same source row,original physical setup,prefix,geometry,input bounds,1sbranch+2sstop,acceptance rules',
    arms=extra,prefix_stage_audit=audits,
    source_sha256={name:hashlib.sha256((HERE/name).read_bytes()).hexdigest() for name in ['run_branch.py','run_branch_batch.py','verify_branch.py','prepare_unfiltered_branches.py']})
(HERE/'branch_extension_protocol.json').write_text(json.dumps(protocol,indent=2)+'\n',encoding='utf-8')
jobs['jobs']+=extra
(HERE/'results/branch_jobs.json').write_text(json.dumps(jobs,indent=2)+'\n',encoding='utf-8')
print('SUPPLEMENTARY_PRE_SG_BRANCHES',len(extra));print(json.dumps(audits,indent=2))
