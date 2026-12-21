"""Hand-computable command and arrival boundaries, including stopping-tail defects."""
from pathlib import Path
import csv,gzip,json,math,tempfile
from control import shape
from analyze import analyze

HERE=Path(__file__).resolve().parent

def csv_write(path,rows):
    with path.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)

def fixture(folder):
    folder.mkdir()
    # At x=9.9, footprint front=10.28, right wall=12.8: exact clearance2.52m.
    base=dict(x=9.9,y=0.,yaw=0.,height=.2,roll=0.,pitch=0.,clearance=2.52)
    rows=[dict(t=(i+1)*.1,**base,goal_distance=.1,state='succeeded',
        command_vx=0.,command_vy=0.,command_wz=0.,applied_vx=0.,applied_vy=0.,applied_wz=0.,
        navigation_error_code=0,scan_wall_ms=1.) for i in range(21)]
    physics=[dict(t=(i+1)*.005,**base,phase='navigation' if i<420 else 'stopping_tail' if i<620 else 'capture_tail',
                  applied_vx=0.,applied_vy=0.,applied_wz=0.) for i in range(650)]
    (folder/'result.json').write_text(json.dumps(dict(status='arrived',scenario='fixture',goal_time=0.,goal_xy=[10.,0.],start_xy=[9.9,0.])))
    (folder/'scene_geometry.json').write_text(json.dumps(dict(components=[],bounds=[-1.,12.8,-3.7,3.7],goal=[10.,0.],start=[9.9,0.],
        projection_height_band=[.05,.85],sensor_heights=[.12],route_cross_x=3.3,safety_bounds=[-.53,.38,-.37,.39],profile='measured',live_geometry_logged=False)))
    (folder/'hit_paths.json').write_text('[""]')
    with gzip.open(folder/'scans.jsonl.gz','wt',encoding='utf-8') as f:
        for r in rows:f.write(json.dumps(dict(t=r['t'],pose=[9.9,0.,0.],heights=[.12],layers=[[12.]*721],fused=[12.]*721,hit_ids=[[0]*721]))+'\n')
    csv_write(folder/'trace.csv',rows);csv_write(folder/'physics_trace.csv',physics)
    return rows,physics

def main():
    assert shape([.2,.1,.35],'reverse')==[.2,.1,.35]
    assert shape([-.1,-.2,0.],'reverse')==[-.1,-.2,0.]
    assert shape([.3,.2,1.4],'existing')==[.15,.1,.7]
    assert shape([0.,.2,0.],'existing')==[0.,.2,0.]
    assert shape([0.,0.,0.],'reverse')==[0.,0.,0.]
    diagonal=shape([.3,.2,0.],'reverse')
    assert abs(diagonal[0]-.2496150883013531)<1e-12
    assert abs(diagonal[1]-.16641005886756874)<1e-12
    for mutation in ['none','lateral_final','tail_drift','tail_collision','wrong_applied_vy','tail_goal_escape','stop_returns_to_origin']:
        with tempfile.TemporaryDirectory(dir=HERE/'work') as temp:
            folder=Path(temp)/'trial';rows,physics=fixture(folder)
            assert analyze(folder)['verdict']=='arrived'
            if mutation=='lateral_final':rows[-1]['command_vy']=.01
            if mutation=='tail_drift':physics[-1].update(x=10.0,clearance=2.42)
            if mutation=='tail_collision':physics[-1].update(x=12.5,clearance=-.08)
            if mutation=='stop_returns_to_origin':physics[-100].update(x=9.96,clearance=2.46)
            if mutation=='wrong_applied_vy':rows[5]['applied_vy']=.1
            if mutation=='tail_goal_escape':
                # .34m final-control error; only3cm tail drift ends at .37m.
                for r in rows:r.update(x=9.66,goal_distance=.34,clearance=2.76)
                for r in physics:r.update(x=9.66,clearance=2.76)
                physics[-1].update(x=9.63,clearance=2.79)
                scene=json.loads((folder/'scene_geometry.json').read_text(encoding='utf-8'));scene['start']=[9.66,0.];(folder/'scene_geometry.json').write_text(json.dumps(scene))
                result=json.loads((folder/'result.json').read_text(encoding='utf-8'));result['start_xy']=[9.66,0.];(folder/'result.json').write_text(json.dumps(result))
                with gzip.open(folder/'scans.jsonl.gz','rt') as f:data=[json.loads(x) for x in f]
                with gzip.open(folder/'scans.jsonl.gz','wt') as f:
                    for r in data:r['pose'][0]=9.66;f.write(json.dumps(r)+'\n')
            csv_write(folder/'trace.csv',rows);csv_write(folder/'physics_trace.csv',physics)
            try:result=analyze(folder)
            except AssertionError:
                assert mutation=='wrong_applied_vy';continue
            assert result['verdict']==('arrived' if mutation=='none' else 'proxy_overlap' if mutation=='tail_collision' else 'stopping_violation' if mutation=='stop_returns_to_origin' else 'not_arrived'),(mutation,result)
    print('COMMAND_AND_TAIL_BOUNDARIES_PASS')

if __name__=='__main__':main()
