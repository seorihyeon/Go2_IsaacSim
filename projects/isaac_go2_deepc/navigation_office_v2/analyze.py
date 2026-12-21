"""Independent raw-trace checks; does not import the simulator or its clearance rule."""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import math
import gzip
from scanner import expected_ray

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


def read_rows(path):
    with path.open(newline='',encoding='utf-8') as f:
        return [{k:(v if k=='state' else float(v) if v not in ['', 'None'] else None)
                 for k,v in r.items()} for r in csv.DictReader(f)]


def crossing(rows,x):
    for a,b in zip(rows,rows[1:]):
        if a['x']<=x<=b['x'] and b['x']>a['x']:
            u=(x-a['x'])/(b['x']-a['x'])
            return a['y']+u*(b['y']-a['y'])
    return None


def analyze(folder):
    result=json.loads((folder/'result.json').read_text(encoding='utf-8'))
    scene=json.loads((folder/'scene_geometry.json').read_text(encoding='utf-8'))
    rows=read_rows(folder/'trace.csv')
    physics=read_rows(folder/'physics_trace.csv')
    assert len(physics)==20*len(rows)
    assert all(abs(r['t']-(i+1)*.1)<1e-8 for i,r in enumerate(rows))
    assert all(abs(r['t']-(i+1)*.005)<1e-8 for i,r in enumerate(physics))
    assert all(all(math.isfinite(v) for v in r.values() if isinstance(v,float)) for r in physics+rows)
    components=scene['components']
    rectangles=[]
    for b in components:
        x,y,z=b['center'];sx,sy,sz=b['size']
        if z-sz/2<.65 and z+sz/2>.05:
            rectangles.append([x-sx/2,x+sx/2,y-sy/2,y+sy/2])
    min_gap=math.inf;overlaps=0;fallen=0
    for r in physics:
        poly=polygon(r['x'],r['y'],r['yaw'])
        lo_x=min(p[0] for p in poly);hi_x=max(p[0] for p in poly)
        lo_y=min(p[1] for p in poly);hi_y=max(p[1] for p in poly)
        wall_gap=min(lo_x+.8,12.8-hi_x,lo_y+2.9,2.9-hi_y)
        collision=wall_gap<0
        min_gap=min(min_gap,wall_gap)
        for rect in rectangles:
            lower=math.hypot(max(rect[0]-hi_x,lo_x-rect[1],0.),max(rect[2]-hi_y,lo_y-rect[3],0.))
            if lower>=min_gap and lower>0:continue
            clipped_area=area(clip_rect(poly,rect))
            if clipped_area>1e-10:collision=True
            min_gap=min(min_gap,gap_to_rect(poly,rect))
        assert collision==(r['clearance'] < -1e-8), ('runtime monitor disagreement',r)
        overlaps+=int(collision)
        fallen+=int(abs(r['roll'])>.8 or abs(r['pitch'])>.8 or r['height']<.1)
    for i,r in enumerate(rows):
        physical_end=physics[i*20+19]
        assert all(abs(r[key]-physical_end[key])<1e-8 for key in ['x','y','yaw','height','roll','pitch']), 'observation not aligned with physical pose'
        assert abs(r['goal_distance']-math.hypot(r['x']-10,r['y']))<1e-8
        assert abs(r['clearance']-min(p['clearance'] for p in physics[i*20:i*20+20]))<1e-8
        assert all(-.100001<=r[key]<=.300001 for key in ['command_vx','applied_vx'])
        assert all(abs(r[key])<=.700001 for key in ['command_wz','applied_wz'])
        if i:
            assert abs(r['applied_vx']-rows[i-1]['command_vx'])<1e-6
            assert abs(r['applied_wz']-rows[i-1]['command_wz'])<1e-6
    last=rows[-11:]
    stopped=len(last)==11 and last[-1]['t']-last[0]['t']>=1-1e-8 and all(r['command_vx']==0 and r['command_wz']==0 for r in last)
    drift=math.hypot(last[-1]['x']-last[0]['x'],last[-1]['y']-last[0]['y'])
    stopped=stopped and drift<.05
    arrived=stopped and all(r['state']=='succeeded' and r['goal_distance']<=.35 for r in last)
    no_route=stopped and all(r['state']=='aborted' and r['navigation_error_code']==208 for r in last)
    verdict='arrived' if arrived else 'no_route_stopped' if no_route else 'not_arrived'
    if not arrived and not no_route and rows[-1]['state']=='aborted':
        verdict='planner_timeout' if rows[-1]['navigation_error_code']==207 else 'navigation_aborted'
    if rows[-1]['state']=='rejected':verdict='goal_rejected'
    if overlaps:verdict='proxy_overlap'
    if fallen:verdict='fallen'
    with gzip.open(folder/'scans.jsonl.gz','rt',encoding='utf-8') as f:
        scans=[json.loads(s) for s in f]
    assert len(scans)==len(rows)
    for observation,r in zip(scans,rows):
        assert abs(observation['t']-r['t'])<1e-8
        assert len(observation['layers'])==4 and all(len(layer)==721 for layer in observation['layers'])
        assert all(abs(min(v)-f)<1e-8 for v,f in zip(zip(*observation['layers']),observation['fused']))
    paths=json.loads((folder/'hit_paths.json').read_text(encoding='utf-8'))
    legs=[b for b in components if b['family']=='leg']
    visibility=[]
    for b in legs:
        name='/World/'+b['name']
        count=0;first=None;min_seen=math.inf
        closest=min(scans,key=lambda o:math.hypot(o['pose'][0]-b['center'][0],o['pose'][1]-b['center'][1]))
        for observation in scans:
            n=sum(sum(paths[j]==name for j in layer) for layer in observation['hit_ids'])
            if n:
                count+=n
                if first is None:first=observation['t']
                min_seen=min(min_seen,math.hypot(observation['pose'][0]-b['center'][0],observation['pose'][1]-b['center'][1]))
        x,y,_=closest['pose'];bx,by,_=b['center']
        distance=math.hypot(bx-x,by-y)
        direction=[(bx-x)/distance,(by-y)/distance,0.]
        visible=any(abs(expected_ray([x,y,h],direction,components)-expected_ray([x,y,h],direction,[b]))<.001
                    for h in [.12,.32] if b['center'][2]-b['size'][2]/2<h<b['center'][2]+b['size'][2]/2)
        visibility.append(dict(name=b['name'],native_ray_hit_count=count,first_hit_s=first,
                               closest_observed_center_distance_m=min_seen if first is not None else None,
                               closest_approach_center_distance_m=distance,
                               center_line_visible_at_closest_observation=visible))
    (folder/'leg_visibility.json').write_text(json.dumps(visibility,indent=2)+'\n',encoding='utf-8')
    return dict(scenario=result['scenario'],directory=folder.name,verdict=verdict,declared_status=result['status'],
                elapsed_from_goal_s=rows[-1]['t']-result['goal_time'],position_error_m=rows[-1]['goal_distance'],
                path_length_m=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(rows,rows[1:])),
                footprint_overlap_physics_samples=overlaps,fallen_physics_samples=fallen,
                min_proxy_euclidean_gap_m=min_gap,physics_samples=len(physics),command_samples=len(rows),
                final_one_second_drift_m=drift,stopped=stopped,navigation_error_code=rows[-1]['navigation_error_code'],
                gate_cross_y_m=crossing(rows,5.),slalom_cross_y_m=[crossing(rows,3.),crossing(rows,6.)],
                distinct_legs_observed=sum(v['native_ray_hit_count']>0 for v in visibility),total_legs=len(visibility),
                median_scan_wall_ms=sorted(r['scan_wall_ms'] for r in rows)[len(rows)//2],
                trace_sha256=hashlib.sha256((folder/'physics_trace.csv').read_bytes()).hexdigest())


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--label',required=True)
    args=parser.parse_args();check_geometry()
    folders=sorted(p for p in (HERE/'results').glob(args.label+'_*') if (p/'trace.csv').is_file())
    assert folders,'No trials'
    results=[analyze(folder) for folder in folders]
    (HERE/'results'/(args.label+'_verification.json')).write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(results,indent=2))
