"""Reconstruct primitive corners independently; do not fit or change a footprint."""
from pathlib import Path
import csv,json,numpy as np
from verify_robot_geometry import reconstruct
HERE=Path(__file__).resolve().parent

def main():
    p=HERE/'results/maneuver'
    metadata=json.loads((p/'collision_geometry.json').read_text(encoding='utf-8'))
    transforms=np.load(p/'link_transforms.npz')['transforms'].astype(float)
    rows=list(csv.DictReader((p/'bounds.csv').open()))
    world=reconstruct(transforms,metadata);root=transforms[:,metadata['root_link_index']]
    x,y,z,w=[root[:,i] for i in range(3,7)]
    yaw=np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))
    delta=world[:,:,:2]-root[:,None,:2]
    bx=np.cos(yaw)[:,None]*delta[:,:,0]+np.sin(yaw)[:,None]*delta[:,:,1]
    by=-np.sin(yaw)[:,None]*delta[:,:,0]+np.cos(yaw)[:,None]*delta[:,:,1]
    bounds=np.column_stack([bx.min(1),bx.max(1),by.min(1),by.max(1)])
    fixed=[-.53,.38,-.37,.39];valid=np.array([r['phase']!='settle' for r in rows])
    escaped=((bounds[:,0]<fixed[0]-1e-5)|(bounds[:,1]>fixed[1]+1e-5)|(bounds[:,2]<fixed[2]-1e-5)|(bounds[:,3]>fixed[3]+1e-5))&valid
    logged=np.array([[float(r[k]) for k in ['xmin','xmax','ymin','ymax']] for r in rows])
    error=float(abs(bounds-logged).max());assert error<2e-6
    motion={}
    for phase in ['left','right','reverse','diagonal_left','diagonal_right']:
        ids=[i for i,r in enumerate(rows) if r['phase']==phase]
        displacement=root[ids[-1],:2]-root[ids[0]-1,:2]
        motion[phase]=dict(world_displacement_m=displacement.tolist(),samples=len(ids))
    assert motion['left']['world_displacement_m'][1]>.3
    assert motion['right']['world_displacement_m'][1]<-.3
    assert motion['reverse']['world_displacement_m'][0]<-.05
    assert escaped.sum()==0
    out=dict(verified=True,colliders=len(metadata['shapes']),samples=len(rows),evaluated_samples=int(valid.sum()),
             envelope_escape_samples=int(escaped.sum()),bounds_max_reconstruction_error_m=error,fixed_bounds=fixed,motion=motion)
    (p/'independent_verification.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out))

if __name__=='__main__':main()
