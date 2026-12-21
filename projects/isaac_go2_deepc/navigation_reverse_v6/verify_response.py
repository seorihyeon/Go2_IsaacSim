"""Independent pose/quaternion response analysis; thresholds are not a plant model."""
from pathlib import Path
import csv,json,math,sys
import numpy as np
from verify_robot_geometry import reconstruct
HERE=Path(__file__).resolve().parent

def main():
    folder=HERE/'results'/(sys.argv[1] if len(sys.argv)>1 else 'response_sweep')
    protocol=json.loads((folder/'protocol.json').read_text(encoding='utf-8'))
    metadata=json.loads((folder/'collision_geometry.json').read_text(encoding='utf-8'))
    limits=protocol['limits'];results=[]
    for trial in protocol['trials']:
        target=folder/f"r{trial['repetition']}_{trial['name']}"
        rows=list(csv.DictReader((target/'trace.csv').open()))
        transforms=np.load(target/'link_transforms.npz')['transforms'].astype(float)
        assert len(rows)==len(transforms)==1600
        root=transforms[:,metadata['root_link_index']]
        x,y,z,w=[root[:,i] for i in range(3,7)]
        yaw=np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))
        world=reconstruct(transforms,metadata);d=world[:,:,:2]-root[:,None,:2]
        bx=np.cos(yaw)[:,None]*d[:,:,0]+np.sin(yaw)[:,None]*d[:,:,1]
        by=-np.sin(yaw)[:,None]*d[:,:,0]+np.cos(yaw)[:,None]*d[:,:,1]
        bounds=np.column_stack([bx.min(1),bx.max(1),by.min(1),by.max(1)])
        logged=np.array([[float(r[k]) for k in ['xmin','xmax','ymin','ymax']] for r in rows])
        assert abs(bounds-logged).max()<2e-6
        assert np.max(abs(root[:,:3]-np.array([[float(r[k]) for k in ['x','y','height']] for r in rows])))<1e-5
        escaped=(bounds[:,0]<limits[0]-1e-5)|(bounds[:,1]>limits[1]+1e-5)|(bounds[:,2]<limits[2]-1e-5)|(bounds[:,3]>limits[3]+1e-5)
        # Exactly 2s settle, 4s drive, 2s stop; use previous frame as interval start.
        angle=yaw[399];rotation=np.array([[math.cos(angle),math.sin(angle)],[-math.sin(angle),math.cos(angle)]])
        first=rotation@(root[799,:2]-root[399,:2])/2
        steady=rotation@(root[1199,:2]-root[799,:2])/2
        drive=rotation@(root[1199,:2]-root[399,:2])
        stop=rotation@(root[-1,:2]-root[1199,:2])
        axis=0 if trial['vx'] else 1;nominal=trial['vx'] or trial['vy']
        speed=steady[axis]*np.sign(nominal) if nominal else 0.
        item=dict(**trial,initial_velocity_body_mps=first.tolist(),steady_velocity_body_mps=steady.tolist(),
          drive_displacement_body_m=drive.tolist(),stop_displacement_body_m=stop.tolist(),
          stop_displacement_norm_m=float(np.linalg.norm(stop)),
          stop_max_displacement_m=float(np.linalg.norm(root[1200:,:2]-root[1199,:2],axis=1).max()),directional_steady_speed_mps=float(speed),
          envelope_escape_samples=int(escaped[400:].sum()),geometry_max_error_m=float(abs(bounds-logged).max()),
          physics_samples=len(rows))
        (target/'verification.json').write_text(json.dumps(item,indent=2)+'\n',encoding='utf-8');results.append(item)
    selected={}
    for group,sign,axis in [('reverse',-1,0),('forward',1,0),('left',1,1),('right',-1,1)]:
        names=sorted(set(r['name'] for r in results if r['name'].startswith(group+'_')))
        acceptable=[]
        for name in names:
            pair=[r for r in results if r['name']==name]
            if all(r['directional_steady_speed_mps']>=.025 and r['stop_max_displacement_m']<.05 and r['envelope_escape_samples']==0 for r in pair):
                acceptable.append(abs(pair[0]['vx'] or pair[0]['vy']))
        selected[group]=min(acceptable) if acceptable else None
    summary=dict(results=results,selected_command_mps=selected,threshold=dict(steady_directional_speed_mps=.025,stop_displacement_m=.05),
                 interpretation='Empirical feasible pure-axis command targets, not identified dynamics or a universal hardware deadband')
    (folder/'summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    print('SELECTED',selected)
    for r in results[:18]:print(r['name'],round(r['directional_steady_speed_mps'],4),r['envelope_escape_samples'])

if __name__=='__main__':main()
