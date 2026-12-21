"""Summarize only logged failure evidence; do not infer costmap cell contents."""
from pathlib import Path
import csv
import json
from analyze import read_rows

HERE=Path(__file__).resolve().parent
metrics=json.loads((HERE/'results/final_verification.json').read_text(encoding='utf-8'))
records=[]
for metric in metrics:
    name=metric['directory'];folder=HERE/'results'/name
    rows=read_rows(folder/'trace.csv')
    plans=json.loads((HERE/'results'/(name+'_paths.json')).read_text(encoding='utf-8'))
    lines=(HERE/'work'/(name+'_nav2.log')).read_text(encoding='utf-8').splitlines()
    evidence=[line for line in lines if any(s in line for s in [
        'detected collision ahead','Controller patience exceeded','no valid path found',
        'Start occupied','Goal failed','Goal succeeded'])]
    records.append(dict(directory=name,verdict=metric['verdict'],
        final_pose={key:rows[-1][key] for key in ['x','y','yaw']},
        min_actual_y_m=min(r['y'] for r in rows),
        minimum_y_last_published_plan_m=min((p[1] for p in plans[-1]['points']),default=None) if plans else None,
        collision_prediction_warnings=sum('detected collision ahead' in line for line in lines),
        controller_patience_exceeded=any('Controller patience exceeded' in line for line in lines),
        planner_no_valid_path=any('no valid path found' in line for line in lines),
        planner_start_occupied=any('Start occupied' in line for line in lines),
        logged_evidence=evidence,
        interpretation_limit='No saved costmap cell snapshot; cannot separate rasterization, heading discretization, partial observation and tracking contributions. Planner no-path is not geometric impossibility.'))
(HERE/'results/outcome_diagnosis.json').write_text(json.dumps(records,indent=2)+'\n',encoding='utf-8')
print('LOGGED_OUTCOME_EVIDENCE_SAVED',len(records))
