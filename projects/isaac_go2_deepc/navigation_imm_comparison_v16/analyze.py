"""Independent raw-trace checks; does not import the simulator or its clearance rule."""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import math
import gzip
from collections import Counter
from scanner import expected_ray
from stopping import final_zero_excursion
from verify_robot_geometry import verify as verify_robot_geometry,direct_gate

HERE = Path(__file__).resolve().parent


def polygon(x, y, yaw, footprint=(-.5,.5,-.32,.32)):
    c, s = math.cos(yaw), math.sin(yaw)
    xmin,xmax,ymin,ymax=footprint
    return [(x+a*c-b*s, y+a*s+b*c) for a,b in
            [(xmin,ymin),(xmax,ymin),(xmax,ymax),(xmin,ymax)]]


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
        return [{k:(v if k in ['state','phase','sync_kind'] else float(v) if v not in ['', 'None'] else None)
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
    bounds=scene['bounds'];goal=scene['goal'];start=scene['start']
    band=scene['projection_height_band'];heights=scene['sensor_heights']
    assert result['goal_xy']==goal and result['start_xy']==start
    rows=read_rows(folder/'trace.csv')
    physics=read_rows(folder/'physics_trace.csv')
    assert len(physics)==20*len(rows)+230
    assert all(r['phase']=='navigation' for r in physics[:20*len(rows)])
    assert all(r['phase'] in ['stopping_tail','capture_tail'] for r in physics[20*len(rows):])
    assert all(abs(r['t']-(i+1)*.1)<1e-8 for i,r in enumerate(rows))
    assert all(abs(r['t']-(i+1)*.005)<1e-8 for i,r in enumerate(physics))
    assert all(all(math.isfinite(v) for v in r.values() if isinstance(v,float)) for r in physics+rows)
    components=scene['components']
    rectangles=[]
    for b in components:
        x,y,z=b['center'];sx,sy,sz=b['size']
        if b.get('collide',True) and z-sz/2<band[1] and z+sz/2>band[0]:
            rectangles.append([x-sx/2,x+sx/2,y-sy/2,y+sy/2])
    min_gap=math.inf;overlaps=0;fallen=0
    for r in physics:
        poly=polygon(r['x'],r['y'],r['yaw'],scene['safety_bounds'])
        lo_x=min(p[0] for p in poly);hi_x=max(p[0] for p in poly)
        lo_y=min(p[1] for p in poly);hi_y=max(p[1] for p in poly)
        wall_gap=min(lo_x-bounds[0],bounds[1]-hi_x,lo_y-bounds[2],bounds[3]-hi_y)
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
        assert all(abs(p[k]-r[k])<3e-8 for p in physics[i*20:i*20+20] for k in ['applied_vx','applied_vy','applied_wz'])
        assert all(abs(r[key]-physical_end[key])<1e-8 for key in ['x','y','yaw','height','roll','pitch']), 'observation not aligned with physical pose'
        assert abs(r['goal_distance']-math.hypot(r['x']-goal[0],r['y']-goal[1]))<1e-8
        assert abs(r['clearance']-min(p['clearance'] for p in physics[i*20:i*20+20]))<1e-8
        assert all(-.150001<=r[key]<=.300001 for key in ['command_vx','applied_vx'])
        assert all(abs(r.get(key,0.))<=.200001 for key in ['command_vy','applied_vy'])
        assert all(abs(r[key])<=.700001 for key in ['command_wz','applied_wz'])
        if i:
            assert abs(r['applied_vx']-rows[i-1]['command_vx'])<1e-6
            assert abs(r['applied_wz']-rows[i-1]['command_wz'])<1e-6
            assert abs(r.get('applied_vy',0.)-rows[i-1].get('command_vy',0.))<1e-6
    assert math.hypot(physics[0]['x']-start[0],physics[0]['y']-start[1])<.2
    last=rows[-11:]
    stopped=len(last)==11 and last[-1]['t']-last[0]['t']>=1-1e-8 and all(r['command_vx']==0 and r.get('command_vy',0.)==0 and r['command_wz']==0 for r in last)
    drift=math.hypot(last[-1]['x']-last[0]['x'],last[-1]['y']-last[0]['y'])
    tail=physics[20*len(rows):]
    assert len(tail)==230 and all(all(r[k]==0 for k in ['applied_vx','applied_vy','applied_wz']) for r in tail)
    tail_drift=math.hypot(tail[-1]['x']-tail[0]['x'],tail[-1]['y']-tail[0]['y'])
    stopped=stopped and drift<.05 and tail_drift<.05
    tail_errors=[math.hypot(r['x']-goal[0],r['y']-goal[1]) for r in tail]
    arrived=stopped and all(r['state']=='succeeded' and r['goal_distance']<=.35 for r in last) and max(tail_errors)<=.35
    if 'mission_goals' in scene:
        arrived=arrived and all(r['waypoint_index']==len(scene['mission_goals'])-1 for r in last)
    no_route=stopped and all(r['state']=='aborted' and r['navigation_error_code']==208 for r in last)
    verdict='arrived' if arrived else 'no_route_stopped' if no_route else 'not_arrived'
    if not arrived and not no_route and rows[-1]['state']=='aborted':
        verdict='planner_timeout' if rows[-1]['navigation_error_code']==207 else 'navigation_aborted'
    if rows[-1]['state']=='rejected':verdict='goal_rejected'
    stop_max,zero_duration=final_zero_excursion(physics)
    settled_arrival=arrived
    if verdict=='arrived' and stop_max>.05:verdict='stopping_violation'
    live=verify_robot_geometry(folder,physics,scene) if scene['live_geometry_logged'] else dict(envelope_violation_physics_samples=0)
    gate=direct_gate(physics,components) if scene['live_geometry_logged'] else {}
    if overlaps:verdict='proxy_overlap'
    if live['envelope_violation_physics_samples']:verdict='envelope_violation'
    if fallen:verdict='fallen'
    with gzip.open(folder/'scans.jsonl.gz','rt',encoding='utf-8') as f:
        scans=[json.loads(s) for s in f]
    assert len(scans)==len(rows)
    for observation,r in zip(scans,rows):
        assert abs(observation['t']-r['t'])<1e-8
        assert all(abs(v-r[k])<1e-8 for v,k in zip(observation['pose'],['x','y','yaw']))
        assert observation['heights']==heights and len(observation['layers'])==len(heights) and all(len(layer)==721 for layer in observation['layers'])
        assert all(abs(min(v)-f)<1e-8 for v,f in zip(zip(*observation['layers']),observation['fused']))
    paths=json.loads((folder/'hit_paths.json').read_text(encoding='utf-8'))
    legs=[b for b in components if b['family']=='leg']
    visibility=[]
    hit_totals={}
    component_centers={'/World/'+b['name']:b['center'][:2] for b in legs}
    for observation in scans:
        counts=Counter(j for layer in observation['hit_ids'] for j in layer if j)
        for index,count in counts.items():
            name=paths[index]
            if name not in component_centers:continue
            x,y=component_centers[name]
            distance=math.hypot(observation['pose'][0]-x,observation['pose'][1]-y)
            stats=hit_totals.setdefault(name,{'count':0,'first':observation['t'],'nearest':math.inf})
            stats['count']+=count;stats['nearest']=min(stats['nearest'],distance)
    for b in legs:
        name='/World/'+b['name']
        stats=hit_totals.get(name,{'count':0,'first':None,'nearest':math.inf})
        count,first,min_seen=stats['count'],stats['first'],stats['nearest']
        closest=min(scans,key=lambda o:math.hypot(o['pose'][0]-b['center'][0],o['pose'][1]-b['center'][1]))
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
    return dict(mode=result.get('mode','fixture'),tail_drift_m=tail_drift,
                maximum_final_zero_displacement_m=stop_max,final_zero_duration_s=zero_duration,
                arrival_with_original_stopping_definition=bool(settled_arrival and not overlaps and not fallen and not live['envelope_violation_physics_samples']),strict_stopping_pass=(stop_max<=.05 if zero_duration>=2. else None),scenario=result['scenario'],profile=scene['profile'],mission=scene.get('mission','fixture'),
                directory=folder.name,verdict=verdict,declared_status=result['status'],**live,**gate,
                elapsed_from_goal_s=physics[-1]['t']-result['goal_time'],navigation_elapsed_s=rows[-1]['t']-result['goal_time'],
                position_error_m=tail_errors[-1],navigation_position_error_m=rows[-1]['goal_distance'],
                path_length_m=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(rows,rows[1:])),
                footprint_overlap_physics_samples=overlaps,fallen_physics_samples=fallen,
                min_proxy_euclidean_gap_m=min_gap,physics_samples=len(physics),command_samples=len(rows),
                final_one_second_drift_m=drift,stopped=stopped,navigation_error_code=rows[-1]['navigation_error_code'],
                primary_gate_cross_y_m=crossing(rows,scene['route_cross_x']),
                route_kind=('not_reached_gate' if crossing(rows,scene['route_cross_x']) is None else
                            'outer_aisle' if crossing(rows,scene['route_cross_x']) < -2.2 else
                            'central_aisle' if .2 <= crossing(rows,scene['route_cross_x']) <= 1.1 else 'other'),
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
