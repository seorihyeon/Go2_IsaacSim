from pathlib import Path
import json,itertools,traceback
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':64,'height':64})
robot=None
try:
    import omni.usd
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.robot.policy.examples import RobotPolicyRunner,get_go2_spec
    from pxr import Usd,UsdGeom,Gf
    here=Path(__file__).resolve().parent
    stage_utils.create_new_stage()
    robot=RobotPolicyRunner(get_go2_spec(),prim_path='/World/Go2',position=[0.,0.,.5]);robot.spawn()
    stage=omni.usd.get_context().get_stage()
    meta=json.loads((here/'results/calibration/collision_geometry.json').read_text())
    differences=[]
    for shape in meta['shapes']:
        prim=stage.GetPrimAtPath(shape['path']);kind=prim.GetTypeName()
        assert kind in ['Cube','Cylinder','Sphere']
        if kind=='Cube':
            size=float(UsdGeom.Cube(prim).GetSizeAttr().Get());half=[size/2]*3;props=dict(size=size)
        elif kind=='Sphere':
            radius=float(UsdGeom.Sphere(prim).GetRadiusAttr().Get());half=[radius]*3;props=dict(radius=radius)
        else:
            cylinder=UsdGeom.Cylinder(prim);radius=float(cylinder.GetRadiusAttr().Get());height=float(cylinder.GetHeightAttr().Get());axis=str(cylinder.GetAxisAttr().Get())
            half=[radius]*3;half['XYZ'.index(axis)]=height/2;props=dict(radius=radius,height=height,axis=axis)
        matrix=UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        inverse=UsdGeom.Xformable(stage.GetPrimAtPath(shape['link'])).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse()
        corners=[list(inverse.Transform(matrix.Transform(Gf.Vec3d(*p)))) for p in itertools.product(*[[-h,h] for h in half])]
        old=shape['corners_link'];error=max(abs(a-b) for p,q in zip(corners,old) for a,b in zip(p,q))
        shape['corners_link']=corners;shape['primitive_properties']=props
        if error>1e-6:differences.append(dict(path=shape['path'],corner_difference_m=error,properties=props,authored_extent=str(UsdGeom.Boundable(prim).GetExtentAttr().Get())))
    (here/'results/calibration/collision_geometry_analytic.json').write_text(json.dumps(meta,indent=2)+'\n',encoding='utf-8')
    (here/'results/primitive_schema_check.json').write_text(json.dumps(dict(different_shapes=differences,total_shapes=len(meta['shapes'])),indent=2)+'\n',encoding='utf-8')
    print('SCHEMA_INSPECT',json.dumps(differences),flush=True)
except BaseException:print(traceback.format_exc(),flush=True);raise
finally:
    if robot is not None:robot.close()
    app.close()
