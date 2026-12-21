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


def fixture(folder, photo=False,measured=False):
    # x=9.9m, goal10m, proxy front10.4m, right wall12.8m ->2.4m gap.
    x,y,gap=(11.55,-2.75,.63) if photo else (9.9,0.,2.4)
    if measured:gap=.58
    goal=[11.65,-2.75] if photo else [10.,0.]
    bounds=[-1.,12.8,-3.7,3.7] if photo else [-.8,12.8,-2.9,2.9]
    heights=[.12,.16,.32,.46,.62,.75] if photo else [.12,.32,.46,.62]
    stationary=dict(x=x,y=y,yaw=0.,height=.2,roll=0.,pitch=0.,clearance=gap)
    physics=[dict(t=(i+1)*.005,**stationary) for i in range(420)]
    rows=[dict(t=(i+1)*.1,**stationary,goal_distance=.1,state='succeeded',
               command_vx=0.,command_wz=0.,applied_vx=0.,applied_wz=0.,
               navigation_error_code=0,scan_wall_ms=1.) for i in range(21)]
    folder.mkdir()
    (folder/'result.json').write_text(json.dumps(dict(status='arrived',scenario='fixture',goal_time=0.,goal_xy=goal,start_xy=[x,y])))
    physical=[-.53,.38,-.37,.39] if measured else [-.5,.5,-.32,.32]
    (folder/'scene_geometry.json').write_text(json.dumps(dict(components=[],bounds=bounds,goal=goal,start=[x,y],projection_height_band=[.05,.85],sensor_heights=heights,route_cross_x=3.3,safety_bounds=physical,profile='fixture',live_geometry_logged=False)))
    (folder/'hit_paths.json').write_text(json.dumps(['']))
    with gzip.open(folder/'scans.jsonl.gz','wt',encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(dict(t=r['t'],pose=[x,y,0.],heights=heights,layers=[[12.]*721 for _ in heights],
                                   fused=[12.]*721,hit_ids=[[0]*721 for _ in heights]))+'\n')
    write_csv(folder/'physics_trace.csv',physics);write_csv(folder/'trace.csv',rows)
    return rows


check_geometry()
results=[]
for corruption in ['legacy_geometry','photo_geometry','measured_geometry','arrival_state','nonzero_final_command','pose_alignment','stale_goal']:
    with tempfile.TemporaryDirectory(dir=HERE/'work',prefix='check_') as temp:
        folder=Path(temp)/'fixture'
        rows=fixture(folder,photo=corruption!='legacy_geometry',measured=corruption=='measured_geometry')
        baseline=analyze(folder)
        assert baseline['verdict']=='arrived'
        assert abs(baseline['min_proxy_euclidean_gap_m']-(2.4 if corruption=='legacy_geometry' else .58 if corruption=='measured_geometry' else .63))<1e-10
        if corruption in ['legacy_geometry','photo_geometry','measured_geometry']:
            results.append(dict(corruption=corruption,verdict='hand_calculated_baseline_pass'));continue
        if corruption=='arrival_state':rows[-1]['state']='active'
        if corruption=='nonzero_final_command':rows[-1]['command_vx']=.01
        if corruption=='pose_alignment':rows[-1].update(x=11.59,goal_distance=.06)
        if corruption=='stale_goal':
            p=folder/'result.json';d=json.loads(p.read_text());d['goal_xy']=[10.,0.];p.write_text(json.dumps(d))
        write_csv(folder/'trace.csv',rows)
        try:verdict=analyze(folder)['verdict']
        except AssertionError:verdict='rejected_corrupt_data'
        assert verdict!='arrived',corruption
        results.append(dict(corruption=corruption,verdict=verdict))
(HERE/'results'/'verification_negative_controls.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
print('THREE_GEOMETRY_GOALS_AND_FOUR_NEGATIVE_CONTROLS_PASS')
