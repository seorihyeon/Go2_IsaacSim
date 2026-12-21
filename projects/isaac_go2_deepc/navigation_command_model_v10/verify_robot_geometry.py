"""Independent matrix reconstruction of every recorded collider corner at 200Hz."""
from pathlib import Path
import json
import numpy as np

def reconstruct(transforms,metadata):
    # Rotation matrices, deliberately independent of runtime's cross-product rule.
    shapes=metadata['shapes']
    points=np.asarray([p for s in shapes for p in s['corners_link']],dtype=float)
    ids=np.asarray([s['link_index'] for s in shapes for _ in s['corners_link']])
    pose=transforms[:,ids,:]
    x,y,z,w=[pose[...,j] for j in range(3,7)]
    r=np.empty(pose.shape[:-1]+(3,3))
    r[...,0,0]=1-2*(y*y+z*z);r[...,0,1]=2*(x*y-z*w);r[...,0,2]=2*(x*z+y*w)
    r[...,1,0]=2*(x*y+z*w);r[...,1,1]=1-2*(x*x+z*z);r[...,1,2]=2*(y*z-x*w)
    r[...,2,0]=2*(x*z-y*w);r[...,2,1]=2*(y*z+x*w);r[...,2,2]=1-2*(x*x+y*y)
    return np.einsum('bnij,nj->bni',r,points)+pose[...,:3]

def verify(folder,physics,scene):
    metadata=json.loads((folder/'collision_geometry.json').read_text(encoding='utf-8'))
    with np.load(folder/'link_transforms.npz') as data:transforms=data['transforms'].astype(np.float64)
    assert transforms.shape==(len(physics),len(metadata['link_paths']),7)
    assert np.isfinite(transforms).all()
    assert np.max(np.abs(np.linalg.norm(transforms[...,3:],axis=-1)-1))<1e-5
    limits=scene['safety_bounds'];violations=0;max_error=0.
    columns=['body_xmin','body_xmax','body_ymin','body_ymax',
             'collider_world_xmin','collider_world_xmax','collider_world_ymin','collider_world_ymax']
    for start in range(0,len(physics),200):
        stop=min(start+200,len(physics));chunk=transforms[start:stop];rows=physics[start:stop]
        root=chunk[:,metadata['root_link_index'],:]
        assert np.max(np.abs(root[:,:3]-np.asarray([[r['x'],r['y'],r['height']] for r in rows])))<1e-5
        x,y,z,w=[root[:,j] for j in range(3,7)]
        yaw=np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))
        logged_yaw=np.asarray([r['yaw'] for r in rows])
        assert np.max(np.abs((yaw-logged_yaw+np.pi)%(2*np.pi)-np.pi))<1e-5
        world=reconstruct(chunk,metadata)
        dx=world[...,0]-root[:,None,0];dy=world[...,1]-root[:,None,1]
        bx=np.cos(yaw)[:,None]*dx+np.sin(yaw)[:,None]*dy
        by=-np.sin(yaw)[:,None]*dx+np.cos(yaw)[:,None]*dy
        bounds=np.column_stack((bx.min(1),bx.max(1),by.min(1),by.max(1),
                                world[...,0].min(1),world[...,0].max(1),world[...,1].min(1),world[...,1].max(1)))
        logged=np.asarray([[r[k] for k in columns] for r in rows]);error=np.max(np.abs(bounds-logged))
        max_error=max(max_error,float(error));assert error<2e-6,('live geometry mismatch',error)
        escaped=(bounds[:,0]<limits[0]-1e-5)|(bounds[:,1]>limits[1]+1e-5)|(bounds[:,2]<limits[2]-1e-5)|(bounds[:,3]>limits[3]+1e-5)
        assert np.array_equal(escaped,np.asarray([bool(r['envelope_violation']) for r in rows]))
        violations+=int(escaped.sum())
    return dict(envelope_violation_physics_samples=violations,geometry_reconstruction_max_error_m=max_error,
                physical_colliders=len(metadata['shapes']))

def direct_gate(physics,components):
    # The common corridor between the two pulled chairs; require the entire
    # collider bound to leave it while the traversal remains inside this band.
    upper=next(b for b in components if b['name']=='FrontChair1_Seat')
    lower=next(b for b in components if b['name']=='CommunalChair2_0_Seat')
    left=min(b['center'][0]-b['size'][0]/2 for b in [upper,lower])
    right=max(b['center'][0]+b['size'][0]/2 for b in [upper,lower])
    bottom=lower['center'][1]+lower['size'][1]/2;top=upper['center'][1]-upper['size'][1]/2
    before=None;outside_count=0;outside_before=0
    for i,r in enumerate(physics):
        outside_count+=int(r['collider_world_ymin']<bottom-1e-6 or r['collider_world_ymax']>top+1e-6)
        if r['collider_world_xmax']<left:before=i;outside_before=outside_count
        if before is None or r['collider_world_xmin']<=right:continue
        if i>before and outside_count==outside_before:
            return dict(direct_gate_passed=True,gate_whole_body_exit_s=r['t'],gate_band_y_m=[bottom,top],gate_exit_x_m=right)
    return dict(direct_gate_passed=False,gate_whole_body_exit_s=None,gate_band_y_m=[bottom,top],gate_exit_x_m=right)
