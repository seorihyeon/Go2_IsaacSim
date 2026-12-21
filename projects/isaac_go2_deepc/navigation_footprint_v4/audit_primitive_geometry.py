"""Reconstruct true primitive bounds, independently of cached authored extent."""
from pathlib import Path
import json,csv,numpy as np
from verify_robot_geometry import reconstruct,direct_gate
HERE=Path(__file__).resolve().parent
metadata=json.loads((HERE/'results/calibration/collision_geometry_analytic.json').read_text())
limits=json.loads((HERE/'geometry_profiles.json').read_text())['measured']['bounds']
def recalc(folder,calibration=False):
    with np.load(folder/'link_transforms.npz') as data:poses=data['transforms'].astype(float)
    with (folder/('bounds.csv' if calibration else 'physics_trace.csv')).open() as f:rows=list(csv.DictReader(f))
    assert len(rows)==len(poses)
    violations=0;observed=[np.inf,-np.inf,np.inf,-np.inf];max_delta=0.;changed=0
    gate_rows=[];derived_rows=[]
    for start in range(0,len(rows),200):
        stop=min(start+200,len(rows));part=poses[start:stop]
        world=reconstruct(part,metadata);root=part[:,metadata['root_link_index']]
        x,y,z,w=[root[:,j] for j in range(3,7)];yaw=np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))
        dx=world[...,0]-root[:,None,0];dy=world[...,1]-root[:,None,1]
        bx=np.cos(yaw)[:,None]*dx+np.sin(yaw)[:,None]*dy
        by=-np.sin(yaw)[:,None]*dx+np.cos(yaw)[:,None]*dy
        bounds=np.column_stack((bx.min(1),bx.max(1),by.min(1),by.max(1),world[...,0].min(1),world[...,0].max(1),world[...,1].min(1),world[...,1].max(1)))
        keys=['xmin','xmax','ymin','ymax'] if calibration else ['body_xmin','body_xmax','body_ymin','body_ymax','collider_world_xmin','collider_world_xmax','collider_world_ymin','collider_world_ymax']
        for i,b in enumerate(bounds):
            r=rows[start+i]
            if calibration:
                reconstructed=dict(r)
                reconstructed.update({key:float(b[j]) for j,key in enumerate(['xmin','xmax','ymin','ymax'])})
                derived_rows.append(reconstructed)
            if calibration and r['phase']=='settle':continue
            delta=max(abs(float(r[k])-b[j]) for j,k in enumerate(keys));max_delta=max(max_delta,delta);changed+=int(delta>2e-6)
            violations+=int(b[0]<limits[0]-1e-5 or b[1]>limits[1]+1e-5 or b[2]<limits[2]-1e-5 or b[3]>limits[3]+1e-5)
            observed=[min(observed[0],b[0]),max(observed[1],b[1]),min(observed[2],b[2]),max(observed[3],b[3])]
            if not calibration:gate_rows.append(dict(t=float(r['t']),collider_world_xmin=b[4],collider_world_xmax=b[5],collider_world_ymin=b[6],collider_world_ymax=b[7]))
    result=dict(directory=folder.name,primitive_envelope_violation_samples=violations,primitive_vs_cached_outer_bound_max_delta_m=float(max_delta),
                changed_outer_bound_samples=changed,primitive_observed_bounds_m=list(map(float,observed)))
    if not calibration:
        scene=json.loads((folder/'scene_geometry.json').read_text());result.update(direct_gate(gate_rows,scene['components']))
    else:
        with (folder/'bounds_schema_reconstructed.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=derived_rows[0]);writer.writeheader();writer.writerows(derived_rows)
    return result
results=[recalc(HERE/'results/calibration',True)]
for m in json.loads((HERE/'results/final_verification.json').read_text()):
    result=recalc(HERE/'results'/m['directory']);result['previous_direct_gate_passed']=m['direct_gate_passed'];results.append(result)
    print('PRIMITIVE_AUDIT',result['directory'],result['primitive_envelope_violation_samples'],result['primitive_vs_cached_outer_bound_max_delta_m'],flush=True)
(HERE/'results/primitive_extent_audit.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
print('PRIMITIVE_GEOMETRY_ALL_FRAMES_AUDITED',len(results))
