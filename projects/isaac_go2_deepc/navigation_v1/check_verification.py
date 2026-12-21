"""Negative controls: corrupt observable outcomes, not implementation call order."""
from pathlib import Path
import csv
import json
import shutil
import tempfile
from analyze import analyze, check_geometry

HERE=Path(__file__).resolve().parent
check_geometry()
cases=[]
for mutation in ['overlap','command_limit','arrival_state','planner_error','missing_detour']:
    scenario='blocked' if mutation=='planner_error' else 'appearing'
    source=HERE/'results'/('acceptance1_'+scenario)
    with tempfile.TemporaryDirectory(prefix='negative_control_',dir=HERE/'work') as temp:
        root=Path(temp)
        target=root/'case'
        target.mkdir()
        for name in ['trace.csv','result.json']:
            shutil.copy2(source/name,target/name)
        paths=root/'case_paths.json'
        shutil.copy2(source.parent/(source.name+'_paths.json'),paths)
        analyze(target)  # Baseline must pass before this one-variable corruption.
        with (target/'trace.csv').open(newline='',encoding='utf-8') as f:
            rows=list(csv.DictReader(f))
        if mutation=='overlap':
            import math
            row=next(r for r in rows if float(r['x'])>5)
            row.update(x='5.5',y='0',goal_distance='4.5')
        elif mutation=='command_limit':rows[100]['command_vx']='0.46'
        elif mutation=='arrival_state':rows[-1]['state']='active'
        elif mutation=='planner_error':rows[-1]['navigation_error_code']='207'
        elif mutation=='missing_detour':
            data=json.loads(paths.read_text(encoding='utf-8'))
            for p in data:
                p['points']=[[x,0.] for x,y in p['points']]
            paths.write_text(json.dumps(data),encoding='utf-8')
        with (target/'trace.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=rows[0].keys())
            writer.writeheader();writer.writerows(rows)
        try:analyze(target)
        except AssertionError:cases.append({'corruption':mutation,'rejected':True})
        else:raise AssertionError('Verification accepted corrupted output: '+mutation)
(HERE/'results'/'verification_negative_controls.json').write_text(json.dumps(cases,indent=2)+'\n',encoding='utf-8')
print('NEGATIVE_CONTROLS_REJECTED',len(cases))
