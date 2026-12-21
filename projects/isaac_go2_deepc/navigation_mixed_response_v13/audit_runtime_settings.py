"""Posthoc actual metadata/YAML and float32 score contract audit."""
from pathlib import Path
import json,re
from trace_io import read,META
R=Path(__file__).resolve().parent;p=json.loads((R/'protocol.json').read_text());contracts=json.loads((R/'controller_contract.json').read_text())['modes'];records=[]
mapping={'dt':'model_dt','temperature':'temperature','gamma':'gamma','ax_max':'ax_max','ax_min':'ax_min','ay_max':'ay_max','ay_min':'ay_min','az_max':'az_max','vx_min':'vx_min','vx_max':'vx_max','vy_max':'vy_max','wz_max':'wz_max','std_vx':'vx_std','std_vy':'vy_std','std_wz':'wz_std'}
for t in p['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";text=(R/'results'/(name+'_sources')/'effective_nav2.yaml').read_text();expected={}
    for field,key in mapping.items():
        matches=re.findall(r'^\s*'+re.escape(key)+r':\s*([-+.0-9]+)\s*$',text,re.M);assert len(matches)==1,(name,key);expected[field]=float(matches[0])
    n=0;selected_structured=selected_gaussian=0;contract=contracts[t['mode']]
    for file in (R/'results'/(name+'_optimizer')).glob('*.gz'):
        a=read(file)['arrays'];metadata=dict(zip(META,a['metadata'].ravel()))
        for field,value in expected.items():assert abs(float(metadata[field])-value)<5e-7,(name,file.name,field)
        target=a['critic_total'] if contract['score_policy'] else a['legacy_total_cost']
        assert memoryview(target).tobytes()==memoryview(a['total_cost']).tobytes(),(name,file.name)
        if contract['selection_policy']:
            selected=int(a['candidate_selection'].ravel()[0]);selected_structured+=int(0<=selected<1000);selected_gaussian+=int(selected>=1000)
        n+=1
    records.append(dict(trial=name,frames=n,actual_settings_equal_effective_yaml=True,primary_score_float32_bytes_exact=True,selected_structured_frames=selected_structured,selected_gaussian_frames=selected_gaussian))
(R/'evidence/actual_runtime_settings.json').write_text(json.dumps(dict(passed=True,frames=sum(r['frames'] for r in records),trials=records),indent=2),encoding='utf-8');print('ACTUAL_SETTINGS_SCORE_CONTRACT_PASS',len(records),sum(r['frames'] for r in records))
