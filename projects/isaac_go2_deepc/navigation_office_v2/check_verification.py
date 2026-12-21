"""Hand-calculated stationary-goal fixture plus independent corruptions."""
from pathlib import Path
import csv
import gzip
import json
import tempfile
from analyze import analyze, check_geometry

HERE=Path(__file__).resolve().parent


def write_csv(path,rows):
    with path.open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)


def fixture(folder):
    # x=9.9m, goal10m, proxy front10.4m, right wall12.8m ->2.4m gap.
    stationary=dict(x=9.9,y=0.,yaw=0.,height=.2,roll=0.,pitch=0.,clearance=2.4)
    physics=[dict(t=(i+1)*.005,**stationary) for i in range(420)]
    rows=[dict(t=(i+1)*.1,**stationary,goal_distance=.1,state='succeeded',
               command_vx=0.,command_wz=0.,applied_vx=0.,applied_wz=0.,
               navigation_error_code=0,scan_wall_ms=1.) for i in range(21)]
    folder.mkdir()
    (folder/'result.json').write_text(json.dumps(dict(status='arrived',scenario='fixture',goal_time=0.)))
    (folder/'scene_geometry.json').write_text(json.dumps(dict(components=[])))
    (folder/'hit_paths.json').write_text(json.dumps(['']))
    with gzip.open(folder/'scans.jsonl.gz','wt',encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(dict(t=r['t'],pose=[9.9,0.,0.],layers=[[12.]*721 for _ in range(4)],
                                   fused=[12.]*721,hit_ids=[[0]*721 for _ in range(4)]))+'\n')
    write_csv(folder/'physics_trace.csv',physics);write_csv(folder/'trace.csv',rows)
    return rows


check_geometry()
results=[]
for corruption in ['arrival_state','nonzero_final_command','pose_alignment']:
    with tempfile.TemporaryDirectory(dir=HERE/'work',prefix='check_') as temp:
        folder=Path(temp)/'fixture'
        rows=fixture(folder)
        assert analyze(folder)['verdict']=='arrived'
        if corruption=='arrival_state':rows[-1]['state']='active'
        if corruption=='nonzero_final_command':rows[-1]['command_vx']=.01
        if corruption=='pose_alignment':rows[-1].update(x=9.95,goal_distance=.05)
        write_csv(folder/'trace.csv',rows)
        try:verdict=analyze(folder)['verdict']
        except AssertionError:verdict='rejected_corrupt_data'
        assert verdict!='arrived',corruption
        results.append(dict(corruption=corruption,verdict=verdict))
(HERE/'results'/'verification_negative_controls.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
print('HAND_CALCULATED_GOAL_AND_THREE_NEGATIVE_CONTROLS_PASS')
