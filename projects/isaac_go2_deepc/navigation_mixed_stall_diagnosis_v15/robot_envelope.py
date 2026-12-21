"""Read-only bounds of every enabled Go2 collider using live PhysX link poses.

Bounding boxes of collision primitives are conservative; no physical shape is
modified. USD is used only for the constant link-local shape, never live poses.
"""
import itertools
import numpy as np


class RobotEnvelope:
    def __init__(self,stage,simulation_view,articulation_paths,root='/World/Go2'):
        from pxr import Usd,UsdGeom,UsdPhysics
        self.view=simulation_view.create_articulation_view(articulation_paths)
        self.links=list(self.view.link_paths[0])
        self.root_link_index=self.links.index(articulation_paths[0])
        shapes=[];points=[];link_ids=[]
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root),Usd.TraverseInstanceProxies()):
            if not prim.HasAPI(UsdPhysics.CollisionAPI):continue
            if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False:continue
            assert prim.IsA(UsdGeom.Boundable),f'Unsupported collider {prim.GetPath()}'
            path=str(prim.GetPath())
            candidates=[p for p in self.links if path==p or path.startswith(p+'/')]
            assert candidates,f'Collider without live articulation link: {path}'
            link=max(candidates,key=len);index=self.links.index(link)
            link_matrix=UsdGeom.Xformable(stage.GetPrimAtPath(link)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            basis=np.asarray([[link_matrix[i][j] for j in range(3)] for i in range(3)])
            assert np.allclose(basis@basis.T,np.eye(3),atol=1e-6),f'Unsupported scaled physics link: {link}'
            inverse=link_matrix.GetInverse()
            kind=prim.GetTypeName()
            if kind=='Cube':
                size=float(UsdGeom.Cube(prim).GetSizeAttr().Get());half=[size/2]*3;properties=dict(size=size)
            elif kind=='Sphere':
                radius=float(UsdGeom.Sphere(prim).GetRadiusAttr().Get());half=[radius]*3;properties=dict(radius=radius)
            elif kind=='Cylinder':
                cylinder=UsdGeom.Cylinder(prim);radius=float(cylinder.GetRadiusAttr().Get())
                height=float(cylinder.GetHeightAttr().Get());axis=str(cylinder.GetAxisAttr().Get())
                half=[radius]*3;half['XYZ'.index(axis)]=height/2
                properties=dict(radius=radius,height=height,axis=axis)
            else:raise AssertionError(f'Unsupported collider primitive: {kind} {path}')
            # Authored extent can be stale or already scaled. Physics uses the
            # primitive schema and local transform, so compute its corners directly.
            matrix=UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            from pxr import Gf
            corners=[list(inverse.Transform(matrix.Transform(Gf.Vec3d(*p))))
                     for p in itertools.product(*[[-h,h] for h in half])]
            shapes.append(dict(path=path,link=link,link_index=index,corners_link=corners,
                               primitive_type=prim.GetTypeName(),primitive_properties=properties))
            points.extend(corners);link_ids.extend([index]*8)
        assert shapes and len(self.links)>=13,'Incomplete robot geometry'
        self.shapes=shapes;self.points=np.asarray(points,dtype=np.float64)
        self.point_links=np.asarray(link_ids)

    def sample(self):
        poses=np.asarray(self.view.get_link_transforms().numpy())[0].astype(np.float64)
        root=np.asarray(self.view.get_root_transforms().numpy())[0].astype(np.float64)
        assert np.allclose(root[:3],poses[self.root_link_index,:3],atol=1e-5)
        transforms=poses[self.point_links]
        q=transforms[:,3:6];w=transforms[:,6:7]
        vertices=self.points+2*np.cross(q,np.cross(q,self.points)+w*self.points)+transforms[:,:3]
        x,y,z,qx,qy,qz,qw=root
        yaw=np.arctan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
        delta=vertices[:,:2]-root[:2];c,s=np.cos(yaw),np.sin(yaw)
        body=np.column_stack((c*delta[:,0]+s*delta[:,1],-s*delta[:,0]+c*delta[:,1]))
        bounds=np.array([body[:,0].min(),body[:,0].max(),body[:,1].min(),body[:,1].max(),
                         vertices[:,2].min(),vertices[:,2].max()])
        world_bounds=np.array([vertices[:,0].min(),vertices[:,0].max(),
                               vertices[:,1].min(),vertices[:,1].max(),vertices[:,2].min(),vertices[:,2].max()])
        return bounds,root,poses,world_bounds

    def metadata(self):
        return dict(link_paths=self.links,root_link_index=self.root_link_index,shapes=self.shapes,
                    live_pose_source='PhysX tensor get_link_transforms, xyzw; no live USD transforms',
                    bound_scope='schema size/radius/height/axis and exact local transforms; authored extent ignored',
                    schema_derived_bounds=True)
