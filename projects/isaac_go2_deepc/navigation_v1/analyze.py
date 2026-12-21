"""Independent raw-trace checks; does not import the simulator or its clearance rule."""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import math

HERE = Path(__file__).resolve().parent


def polygon(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x+a*c-b*s, y+a*s+b*c) for a,b in
            [(-.5,-.32),(.5,-.32),(.5,.32),(-.5,.32)]]


def clip_rect(poly, rect):
    # Sutherland-Hodgman clipping, independent of runtime separating-axis monitor.
    for axis, boundary, direction in [(0,rect[0],1),(0,rect[1],-1),
                                      (1,rect[2],1),(1,rect[3],-1)]:
        result = []
        if not poly: break
        previous = poly[-1]
        for point in poly:
            inside = direction*(point[axis]-boundary) >= 0
            old_inside = direction*(previous[axis]-boundary) >= 0
            if inside != old_inside:
                fraction = (boundary-previous[axis])/(point[axis]-previous[axis])
                result.append(tuple(previous[j]+fraction*(point[j]-previous[j]) for j in [0,1]))
            if inside: result.append(point)
            previous = point
        poly = result
    return poly


def area(poly):
    return abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(poly,poly[1:]+poly[:1])))/2


def point_segment(p,a,b):
    length2 = sum((b[j]-a[j])**2 for j in [0,1])
    u = max(0,min(1,sum((p[j]-a[j])*(b[j]-a[j]) for j in [0,1])/length2))
    return math.hypot(*(p[j]-a[j]-u*(b[j]-a[j]) for j in [0,1]))


def gap_to_rect(poly, rect):
    if area(clip_rect(poly,rect)) > 1e-12: return 0.
    other = [(rect[0],rect[2]),(rect[1],rect[2]),(rect[1],rect[3]),(rect[0],rect[3])]
    return min([point_segment(p,a,b) for p in poly for a,b in zip(other,other[1:]+other[:1])]
               +[point_segment(p,a,b) for p in other for a,b in zip(poly,poly[1:]+poly[:1])])


def check_geometry():
    obstacle = [4.75,6.25,-1.1,1.1]
    assert abs(gap_to_rect(polygon(5.5,1.8,0),obstacle)-.38) < 1e-12
    assert abs(area(clip_rect(polygon(5.5,0,0),obstacle))-.64) < 1e-12
    assert abs(gap_to_rect(polygon(7.5,0,0),obstacle)-.75) < 1e-12
    assert abs(area(clip_rect(polygon(5.5,0,math.pi/2),obstacle))-.64) < 1e-12


def analyze(folder):
    declared = json.loads((folder/'result.json').read_text(encoding='utf-8'))
    scenario = declared['scenario']
    with (folder/'trace.csv').open(encoding='utf-8',newline='') as f:
        rows = [{k:(v if k=='state' else float(v) if v not in ['','None'] else None)
                 for k,v in r.items()} for r in csv.DictReader(f)]
    assert rows and all(abs(r['t']-(i+1)*.1)<1e-9 for i,r in enumerate(rows))
    assert all(all(math.isfinite(v) for v in r.values() if isinstance(v,float)) for r in rows)
    errors = [math.hypot(r['x']-10,r['y']) for r in rows]
    assert max(abs(e-r['goal_distance']) for e,r in zip(errors,rows)) < 1e-8
    overlap = 0
    physical_gap = []
    rect = [5.,6.,-2.9,2.9] if scenario=='blocked' else [4.75,6.25,-1.1,1.1]
    for r in rows:
        poly = polygon(r['x'],r['y'],r['yaw'])
        wall_gap = min(min(p[0]+.8,12.8-p[0],p[1]+2.9,2.9-p[1]) for p in poly)
        obj_gap = gap_to_rect(poly,rect) if r['obstacle_active'] else math.inf
        if wall_gap < 0 or (r['obstacle_active'] and area(clip_rect(poly,rect))>1e-12): overlap += 1
        physical_gap.append(min(wall_gap,obj_gap))
    assert overlap==0, f'{folder.name}: geometric overlap at {overlap} samples'
    assert min(r['clearance'] for r in rows)>0
    assert all(abs(r['roll'])<=.8 and abs(r['pitch'])<=.8 and r['height']>=.1 for r in rows)
    assert all(-.100001<=r[k]<=.450001 for r in rows for k in ['command_vx','applied_vx'])
    assert all(abs(r[k])<=.700001 for r in rows for k in ['command_wz','applied_wz'])
    for old,r in zip(rows,rows[1:]):
        assert abs(old['command_vx']-r['applied_vx'])<1e-6
        assert abs(old['command_wz']-r['applied_wz'])<1e-6
    metrics = dict(scenario=scenario, samples=len(rows), result_directory=folder.name,
                   position_error_m=errors[-1], elapsed_from_goal_s=rows[-1]['t']-declared['goal_time'],
                   path_length_m=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(rows,rows[1:])),
                   min_euclidean_footprint_gap_m=min(physical_gap), footprint_overlap_samples=overlap,
                   max_abs_y_m=max(abs(r['y']) for r in rows),
                   max_abs_roll_deg=max(abs(r['roll']) for r in rows)*180/math.pi,
                   max_abs_pitch_deg=max(abs(r['pitch']) for r in rows)*180/math.pi,
                   last_second_displacement_m=math.hypot(rows[-1]['x']-rows[-11]['x'],rows[-1]['y']-rows[-11]['y']),
                   trace_sha256=hashlib.sha256((folder/'trace.csv').read_bytes()).hexdigest())
    assert rows[-1]['t']-rows[-11]['t']>=1.-1e-9
    assert all(r['command_vx']==0 and r['command_wz']==0 for r in rows[-11:])
    assert metrics['last_second_displacement_m']<.05
    if scenario=='blocked':
        assert all(r['state']=='aborted' and r['navigation_error_code']==208 for r in rows[-11:])
        assert max(r['x'] for r in rows)<4.5
        metrics['verdict']='blocked_and_stopped'
    else:
        assert all(r['state']=='succeeded' and e<=.35 for r,e in zip(rows[-11:],errors[-11:]))
        assert declared['status']=='arrived'
        through = [r for r in rows if 4.75<=r['x']<=6.25]
        if scenario!='clear':
            assert through and min(abs(r['y']) for r in through)>1.42
            metrics['min_lateral_offset_beside_box_m']=min(abs(r['y']) for r in through)
        metrics['verdict']='arrived_without_overlap'
    paths = json.loads((folder.parent/(folder.name+'_paths.json')).read_text(encoding='utf-8'))
    metrics['path_publications']=len(paths)
    metrics['distinct_path_geometries']=len({json.dumps(p['points']) for p in paths})
    if scenario=='appearing':
        appearance=next(r['t'] for r in rows if r['obstacle_active'])
        before = [p for p in paths if p['t']<appearance]
        after = [p for p in paths if p['t']>=appearance and
                 any(4.75<=x<=6.25 and abs(y)>1.42 for x,y in p['points'])]
        assert before and max(abs(y) for x,y in before[0]['points'])<.2
        assert after and after[0]['t']<appearance+3
        metrics.update(obstacle_appeared_s=appearance,
                       first_detour_plan_s=after[0]['t'],
                       scan_to_detour_sim_seconds=after[0]['t']-appearance)
    scans_file=folder/'scans.jsonl'
    if scans_file.exists():
        scans=[json.loads(s) for s in scans_file.read_text(encoding='utf-8').splitlines()]
        assert len(scans)==len(rows) and all(len(s['ranges'])==361 for s in scans)
        assert all(abs(s['t']-r['t'])<1e-9 for s,r in zip(scans,rows))
        if scenario=='appearing':
            i=next(i for i,r in enumerate(rows) if r['obstacle_active'])
            metrics['forward_scan_before_m']=scans[i-1]['ranges'][180]
            metrics['forward_scan_after_m']=scans[i]['ranges'][180]
            assert metrics['forward_scan_before_m']-metrics['forward_scan_after_m']>5
    return metrics


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--label',required=True)
    args=parser.parse_args()
    check_geometry()
    frozen=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))['frozen_control_files']
    for scenario in ['static','appearing','blocked']:
        sources=HERE/'results'/f'{args.label}_{scenario}_sources'
        for name,digest in frozen.items():
            assert hashlib.sha256((sources/name).read_bytes()).hexdigest()==digest, name+' drifted'
    results=[analyze(HERE/'results'/f'{args.label}_{s}') for s in ['static','appearing','blocked']]
    output=HERE/'results'/f'{args.label}_verification.json'
    output.write_text(json.dumps({'independent_geometry_checks':'passed','trials':results},indent=2)+'\n',encoding='utf-8')
    print(json.dumps(results,indent=2))
