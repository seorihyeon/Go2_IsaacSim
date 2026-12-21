"""Check native replay state equality and actual response independently."""
from pathlib import Path
import csv,json,math,hashlib
from trace_io import np
from verify_robot_geometry import verify as geometry_verify
from analyze import polygon,clip_rect,area
HERE=Path(__file__).resolve().parent
def read_rows(p):
    with p.open(newline='') as f:return [{k:(v if k=='phase' else float(v)) for k,v in r.items()} for r in csv.DictReader(f)]
def verify(name):
    folder=HERE/'results'/name;record=json.loads((folder/'result.json').read_text());source=HERE/'results'/record['source']
    physics=read_rows(folder/'physics_trace.csv');original=read_rows(source/'physics_trace.csv');n=int(record['branch_frame'])
    spec=json.loads(Path(record['branch_spec']).read_text())
    commands=spec['prefix']+spec['commands']+[[0.,0.,0.]]*20
    assert len(physics)==len(commands)*20
    for i,command in enumerate(commands):
        measured=np.array([[r['applied_vx'],r['applied_vy'],r['applied_wz']] for r in physics[i*20:(i+1)*20]])
        assert np.max(abs(measured-command))<4e-8
        assert -.150001<=command[0]<=.300001 and abs(command[1])<=.200001 and abs(command[2])<=.700001
        assert math.hypot(command[0],command[1])<=.300001
    links=np.load(folder/'link_transforms.npz')['transforms'].astype(float)
    source_links=np.load(source/'link_transforms.npz')['transforms'].astype(float)
    assert n>200 and len(physics)==n+600
    position_error=float(np.max(abs(links[n-200:n,:,:3]-source_links[n-200:n,:,:3])))
    quaternion_error=float(np.max(abs(links[n-200:n,:,3:]-source_links[n-200:n,:,3:])))
    velocity_error=float(np.max(abs(np.diff(links[n-20:n,:,:3],axis=0)-np.diff(source_links[n-20:n,:,:3],axis=0)))/.005)
    aligned=position_error<=1e-4 and quaternion_error<=1e-3 and velocity_error<=.005
    scene=json.loads((folder/'scene_geometry.json').read_text());geom=geometry_verify(folder,physics,scene)
    bounds=scene['safety_bounds'];rects=[]
    for c in scene['components']:
        x,y,z=c['center'];sx,sy,sz=c['size']
        if c['collide'] and z-sz/2<.85 and z+sz/2>.05:rects.append((x-sx/2,x+sx/2,y-sy/2,y+sy/2))
    overlap=0;falls=0
    for r in physics[n:]:
        poly=polygon(r['x'],r['y'],r['yaw'],bounds)
        overlap+=any(area(clip_rect(poly,rect))>1e-8 for rect in rects)
        falls+=abs(r['roll'])>.8 or abs(r['pitch'])>.8 or r['height']<.1
    before=physics[n-1];drive=physics[n+199];end=physics[-1];yaw=before['yaw']
    def motion(r):
        dx=r['x']-before['x'];dy=r['y']-before['y']
        return dict(backward_m=-(math.cos(yaw)*dx+math.sin(yaw)*dy),lateral_m=-math.sin(yaw)*dx+math.cos(yaw)*dy,
                    goal_progress_m=math.hypot(before['x']-scene['goal'][0],before['y']-scene['goal'][1])-math.hypot(r['x']-scene['goal'][0],r['y']-scene['goal'][1]))
    maximum_stop=max(math.hypot(r['x']-drive['x'],r['y']-drive['y']) for r in physics[n+200:])
    actual_replay_error=float(np.max(abs(links[n:n+200,:,:3]-source_links[n:n+200,:,:3]))) if record['arm']=='actual' else None
    output=dict(directory=name,source=record['source'],arm=record['arm'],cycle_id=record['cycle_id'],aligned=aligned,
        prefix_position_max_error_m=position_error,prefix_quaternion_max_error=quaternion_error,prefix_velocity_max_error_mps=velocity_error,
        actual_future_position_max_error_m=actual_replay_error,drive=motion(drive),after_stop=motion(end),max_stopping_excursion_m=maximum_stop,
        overlaps=int(overlap),fallen_samples=int(falls),geometry=geom,
        physically_admissible=bool(not overlap and not falls and not geom['envelope_violation_physics_samples']),
        detectable_initial_back_motion=bool(motion(drive)['backward_m']>.025),
        physics_sha256=hashlib.sha256((folder/'physics_trace.csv').read_bytes()).hexdigest(),scope='1s command prefix plus2s zero; not steady-speed test')
    output['qualified_initial_motion']=bool(output['aligned'] and output['physically_admissible'] and maximum_stop<=.05 and output['detectable_initial_back_motion'])
    (folder/'verification.json').write_text(json.dumps(output,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(output));return output
if __name__=='__main__':
    import sys;verify(sys.argv[1])
