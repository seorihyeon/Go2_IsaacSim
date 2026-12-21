"""Read-only plant diagnosis: no MPPI, NARX control, ROS, or hardware.

Uses the same SDK setup, physics/command periods and ordering as v11.
New analysis tooling only; no parent runtime or SDK source is modified.
"""
from pathlib import Path
import sys,json,csv,math,time,traceback,argparse,hashlib
R=Path(__file__).resolve().parent;B=R.parent/'navigation_proposal_prior_v11'
sys.path.insert(0,str(B))
p=argparse.ArgumentParser();p.add_argument('--world',choices=['free','room'],required=True);args,_=p.parse_known_args()
from isaacsim import SimulationApp
app=SimulationApp({'headless':True});robot=None
try:
    import numpy as np
    import omni.usd
    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.experimental.objects import GroundPlane,DomeLight
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.robot.policy.examples import RobotPolicyRunner,get_go2_spec
    from pxr import UsdGeom,UsdPhysics,Gf
    from robot_envelope import RobotEnvelope
    from layout import build_layout,safety_rectangles
    from footprint import safety_bounds
    from runtime_geometry import ProxyMonitor
    stage_utils.create_new_stage();stage_utils.set_stage_up_axis('Z');stage_utils.set_stage_units(meters_per_unit=1.)
    GroundPlane('/World/Ground',colors=[.71,.72,.70],templates=None)
    DomeLight('/World/Light').set_intensities(1400)
    stage=omni.usd.get_context().get_stage();parts=build_layout('baseline') if args.world=='room' else []
    for part in parts:
        prim=UsdGeom.Cube.Define(stage,'/World/'+part['name']);prim.CreateSizeAttr(1.)
        prim.AddTranslateOp().Set(Gf.Vec3d(*part['center']));prim.AddScaleOp().Set(Gf.Vec3f(*part['size']))
        if part['collide']:UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
    monitor=ProxyMonitor(safety_rectangles(parts),safety_bounds()) if parts else None
    robot=RobotPolicyRunner(get_go2_spec(),prim_path='/World/Go2',position=[1.5,0.,.5]);robot.spawn()
    SimulationManager.setup_simulation(dt=robot.physics_dt,device='cpu');app_utils.play();app.update()
    robot.restart_from_default_state([0.,0.,0.]);assert abs(robot.physics_dt-.005)<1e-10
    env=RobotEnvelope(stage,SimulationManager.get_physics_simulation_view(),robot.articulation.paths)
    protocol=json.loads((R/'ablation_protocol.json').read_text())
    world=R/'results'/'components';world.mkdir(parents=True,exist_ok=False)
    (world/'collision_geometry.json').write_text(json.dumps(env.metadata(),indent=2),encoding='utf-8')
    for case in [c for c in protocol['cases'] if c['world']==args.world]:
        folder=world/case['name'];folder.mkdir();robot.restart_from_default_state([0.,0.,0.])
        commands=np.asarray(case['commands'],dtype=np.float32);rows=[];physical=[];links=[]
        def sample():
            bounds,root,link,wb=env.sample();x,y,z,w=root[3:7]
            yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));roll=math.atan2(2*(w*x+y*z),1-2*(x*x+y*y));pitch=math.asin(max(-1.,min(1.,2*(w*y-z*x))))
            return np.array([root[0],root[1],yaw]),float(root[2]),roll,pitch,bounds,link
        for _ in range(400):SimulationManager.step();robot.step(robot.physics_dt,np.zeros(3,dtype=np.float32))
        previous,height,roll,pitch,_,_=sample();initial=previous.copy()
        for k,u in enumerate(commands):
            for j in range(20):
                SimulationManager.step();robot.step(robot.physics_dt,u)
                pos,z,roll,pitch,bounds,link=sample();links.append(link.astype(np.float32))
                physical.append([len(physical)*.005+.005,*pos,z,roll,pitch,*u,
                                 monitor.gap(pos) if monitor else 999.,float(np.max(np.abs(robot._controller._last_action)))])
            current,height,roll,pitch,bounds,link=sample();delta=current-previous;delta[2]=(delta[2]+math.pi)%(2*math.pi)-math.pi
            c,s=math.cos(current[2]),math.sin(current[2]);vel=[(c*delta[0]+s*delta[1])/.1,(-s*delta[0]+c*delta[1])/.1,delta[2]/.1]
            rows.append(dict(t=(k+1)*.1,x=current[0],y=current[1],yaw=current[2],height=height,roll=roll,pitch=pitch,
                             vx=vel[0],vy=vel[1],wz=vel[2],applied_vx=float(u[0]),applied_vy=float(u[1]),applied_wz=float(u[2])))
            previous=current
        with (folder/'trace.csv').open('w',newline='',encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
        fields=['t','x','y','yaw','height','roll','pitch','applied_vx','applied_vy','applied_wz','proxy_clearance','max_abs_raw_action']
        np.savez_compressed(folder/'physics.npz',values=np.array(physical),fields=np.array(fields),links=np.array(links),commands=commands,initial_pose=initial)
        result=dict(name=case['name'],world=args.world,samples=len(rows),physics_samples=len(physical),initial_pose=initial.tolist(),
                    minimum_proxy_clearance=float(np.min(np.asarray(physical)[:,10])),
                    sdk_policy='NVIDIA bundled get_go2_spec physx',no_controller=True,no_prediction_model_control=True,no_real_robot=True)
        (folder/'result.json').write_text(json.dumps(result,indent=2),encoding='utf-8');print('PROBE_DONE',args.world,case['name'],len(rows),flush=True)
except BaseException:
    (R/'work'/('error_'+args.world+'.txt')).write_text(traceback.format_exc(),encoding='utf-8');raise
finally:
    if robot is not None:robot.close()
    app.close()
