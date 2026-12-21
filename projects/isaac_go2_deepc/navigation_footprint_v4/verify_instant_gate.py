"""Independent physical diagnostic check using each current full-body box."""
from pathlib import Path
import json,gzip,math,hashlib
from analyze import read_rows,polygon,clip_rect,area,gap_to_rect
from verify_robot_geometry import verify,direct_gate

def analyze(folder):
    scene=json.loads((folder/'scene_geometry.json').read_text());result=json.loads((folder/'result.json').read_text())
    assert scene['collision_safety_mode']=='instantaneous_full_body_box'
    assert 'NO Nav2' in result['navigation_backend']
    rows=read_rows(folder/'trace.csv');physics=read_rows(folder/'physics_trace.csv')
    assert len(physics)==20*len(rows)
    live=verify(folder,physics,scene)
    rects=[];lo,hi=scene['projection_height_band'];bounds=scene['bounds']
    for b in scene['components']:
        x,y,z=b['center'];sx,sy,sz=b['size']
        if b['collide'] and z-sz/2<hi and z+sz/2>lo:rects.append([x-sx/2,x+sx/2,y-sy/2,y+sy/2])
    minimum=math.inf;overlaps=0;falls=0
    for i,r in enumerate(physics):
        assert abs(r['t']-(i+1)*.005)<1e-8
        local=[r[k] for k in ['body_xmin','body_xmax','body_ymin','body_ymax']]
        poly=polygon(r['x'],r['y'],r['yaw'],local)
        lx=min(p[0] for p in poly);hx=max(p[0] for p in poly);ly=min(p[1] for p in poly);hy=max(p[1] for p in poly)
        wall=min(lx-bounds[0],bounds[1]-hx,ly-bounds[2],bounds[3]-hy);collision=wall<0;minimum=min(minimum,wall)
        for rect in rects:
            lower=math.hypot(max(rect[0]-hx,lx-rect[1],0.),max(rect[2]-hy,ly-rect[3],0.))
            if lower>=minimum and lower>0:continue
            collision=collision or area(clip_rect(poly,rect))>1e-10
            minimum=min(minimum,gap_to_rect(poly,rect))
        assert collision==(r['clearance']<-1e-8)
        overlaps+=int(collision);falls+=int(abs(r['roll'])>.8 or abs(r['pitch'])>.8 or r['height']<.1)
    for i,r in enumerate(rows):
        assert abs(r['t']-(i+1)*.1)<1e-8
        assert r['state'] in ['idle','line_tracking','line_stopping']
        assert all(abs(r[k]-physics[20*i+19][k])<1e-8 for k in ['x','y','yaw','height','roll','pitch'])
        assert abs(r['clearance']-min(p['clearance'] for p in physics[20*i:20*i+20]))<1e-8
        assert abs(r['command_vx'])<=.120001 and abs(r['command_wz'])<=.350001
        if i:assert abs(r['applied_vx']-rows[i-1]['command_vx'])<1e-6 and abs(r['applied_wz']-rows[i-1]['command_wz'])<1e-6
    with gzip.open(folder/'scans.jsonl.gz','rt',encoding='utf-8') as f:scans=[json.loads(line) for line in f]
    assert len(scans)==len(rows)
    for scan,r in zip(scans,rows):
        assert abs(scan['t']-r['t'])<1e-8
        assert all(abs(a-r[k])<1e-8 for a,k in zip(scan['pose'],['x','y','yaw']))
        assert all(abs(min(v)-x)<1e-8 for v,x in zip(zip(*scan['layers']),scan['fused']))
    last=rows[-11:];drift=math.hypot(last[-1]['x']-last[0]['x'],last[-1]['y']-last[0]['y'])
    stopped=len(last)==11 and last[-1]['t']-last[0]['t']>=1-1e-8 and drift<.05 and all(r['state']=='line_stopping' and r['command_vx']==0 and r['command_wz']==0 for r in last)
    out=len(physics)>=200 and all(r['collider_world_xmin']>3.65 for r in physics[-200:])
    gate=direct_gate(physics,scene['components'])
    safe=overlaps==0 and falls==0 and live['envelope_violation_physics_samples']==0
    return dict(directory=folder.name,diagnostic_verdict='passed' if stopped and out and safe and gate['direct_gate_passed'] else 'not_verified',
                declared_status=result['status'],navigation_backend=result['navigation_backend'],**live,**gate,
                footprint_overlap_physics_samples=overlaps,fallen_physics_samples=falls,
                min_proxy_euclidean_gap_m=minimum,stopped=stopped,final_one_second_drift_m=drift,
                full_body_out_during_final_stop=out,elapsed_from_goal_s=rows[-1]['t']-result['goal_time'],
                trace_sha256=hashlib.sha256((folder/'physics_trace.csv').read_bytes()).hexdigest())
