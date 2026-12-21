from pathlib import Path
import sys,time,json,math,traceback
out = Path(__file__).resolve().parents[2] / "projects/isaac_go2_deepc/contact_v21"
wd=Path(__file__).parent
sys.path.insert(0,str(out.parent/'navigation_room_noise_v19'))
raw=out/'raw'
raw.mkdir(exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
robot=None
try:
    import numpy as np,omni.usd
    from pxr import UsdGeom,UsdPhysics,Gf
    from omni.physx import get_physx_scene_query_interface
    import isaacsim.core.experimental.utils.app as au
    import isaacsim.core.experimental.utils.stage as su
    from isaacsim.core.experimental.objects import GroundPlane
    from isaacsim.core.simulation_manager import SimulationManager as SM
    from isaacsim.robot.policy.examples import RobotPolicyRunner,get_go2_spec
    from robot_envelope import RobotEnvelope
    su.create_new_stage()
    su.set_stage_up_axis('Z')
    su.set_stage_units(meters_per_unit=1.)
    GroundPlane('/World/Ground')
    stage=omni.usd.get_context().get_stage()
    for h in range(1,51):
        box=UsdGeom.Cube.Define(stage,'/World/Step'+str(h))
        box.CreateSizeAttr(1.)
        box.AddTranslateOp().Set(Gf.Vec3d(3.,4.*h,h*.005-.25))
        box.AddScaleOp().Set(Gf.Vec3f(6.,3.8,.5+h*.01))
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    spec=get_go2_spec()
    robot=RobotPolicyRunner(spec,prim_path='/World/Go2',position=[-1.,0.,.5])
    robot.spawn()
    from pxr import PhysxSchema
    feet=['/World/Go2/'+leg+'_foot' for leg in ['FL','FR','RL','RR']]
    for leg in feet:
        prim=stage.GetPrimAtPath(leg)
        PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
    dt=robot.physics_dt
    SM.setup_simulation(dt=dt,device='cpu')
    au.play()
    app.update()
    zero=np.zeros(3,dtype=np.float32)
    robot.restart_from_default_state([0.,0.,0.])
    env=RobotEnvelope(stage,SM.get_physics_simulation_view(),robot.articulation.paths)
    view=env.view
    query=get_physx_scene_query_interface()
    def floor(x,y):
        hits=[]
        def callback(hit):
            if not str(hit.collision).startswith('/World/Go2/'):hits.append(1.-float(hit.distance))
            return True
        query.raycast_all((x,y,1.),(0.,0.,-1.),2.,callback)
        return max(hits)
    probes={h:[floor(x,4.*h) for x in [-.01,.01,5.99,6.01]] for h in range(51)}
    for h,z in probes.items():assert np.allclose(z,[0,h*.01,h*.01,0],atol=.0001),(h,z)
    (out/'physics.json').write_text(json.dumps(dict(dt=dt,policy=spec.name,geometry=env.metadata(),surface_m=probes),indent=2))
    print('GEOMETRY',dt,spec.name,flush=True)
    floorPaths=[str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith('/World/Ground') and p.HasAPI(UsdPhysics.CollisionAPI)]
    print("GROUND",floorPaths,flush=True)
    assert len(floorPaths)==1
    cv=SM.get_physics_simulation_view().create_rigid_contact_view(feet,filter_patterns=[floorPaths for leg in feet],max_contact_data_count=64)
    print('SENSORS',cv.sensor_paths,cv.filter_paths,cv.sensor_count,cv.filter_count,flush=True)
    assert cv.sensor_count==4 and cv.filter_count==1
    order=[next(i for i,path in enumerate(cv.sensor_paths) if str(path)==leg or str(path).startswith(leg+'/')) for leg in feet]
    masses=view.get_masses().numpy()[0].copy().reshape(-1)
    com=view.get_coms().numpy()[0].copy()
    print('MASS',masses,masses.sum(),flush=True)
    labels=list(view.shared_metatype.dof_names)
    (out/'instrument.json').write_text(json.dumps(dict(leg_links=feet,sensor_paths=list(cv.sensor_paths),reorder=order,ground=floorPaths,masses=masses.tolist(),coms=com.tolist(),dofs=labels),indent=2))
    def trial(key):
        direction,h,v,d,angle=key
        target=raw/('%s_%02d_%02d_%03d_%+03d.npz'%tuple(key))
        if target.exists():return
        edge=0 if direction=='up' else 6
        high=h*.01 if edge else 0
        a=math.radians(angle)
        origin=[edge-d*.01,h*4.,high+.5]
        robot.restart_from_default_state([0.,0.,0.])
        robot.articulation.set_world_poses(positions=[origin],orientations=[[math.cos(a/2),0.,0.,math.sin(a/2)]])
        drive=np.array([v*.01,0.,0.],np.float32)
        t=time.monotonic()
        frames=[]
        from collections import defaultdict
        samples=defaultdict(list)
        for phase,seconds,cmd in [('settle',2.,zero),('drive',(d+55)/v+3.,drive),('stop',1.5,zero)]:
            for i in range(round(seconds/dt)):
                SM.step()
                for name,read in [('n',cv.get_normal_contact_force_matrix),('t',cv.get_friction_contact_force_matrix),('net_n',cv.get_net_normal_contact_forces),('net_t',cv.get_net_friction_contact_forces)]:
                    samples[name].append(read(dt).numpy().reshape(4,3)[order].copy())
                for name,read in [('vel',view.get_link_velocities),('tau',view.get_dof_actuation_forces),('qd',view.get_dof_velocities),('q',view.get_dof_positions)]:
                    samples[name].append(read().numpy()[0].copy())
                forces,anchors,counts,starts=cv.get_friction_contact_data(dt)
                cc=counts.numpy().reshape(-1)[order].copy()
                ii=starts.numpy().reshape(-1)[order].copy()
                ff=forces.numpy()
                aa=anchors.numpy()
                assert max(cc)<=4
                anchor=np.zeros((4,4,6),dtype=np.float32)
                for l,(c,j) in enumerate(zip(cc,ii)):
                    if c:
                        anchor[l,:c,:3]=aa[j:j+c]
                        anchor[l,:c,3:]=ff[j:j+c]
                samples['anchors'].append(anchor)
                samples['counts'].append(cc)
                robot.step(dt,cmd)
                f=view.get_link_transforms().numpy()[0].copy()
                frames.append(f)
                root=f[env.root_link_index]
                if phase=='drive' and (root[0]-edge>=.55 or root[3]**2+root[4]**2>.5 or abs(root[1]-origin[1])>1.4):break
            if phase=='settle':
                assert abs(root[2]-high-.22)<.05 and abs(root[0]-origin[0])<.16 and abs(root[1]-origin[1])<.10,(key,root)
            if phase=='drive':stop=len(frames)
        data=np.array(frames)
        assert np.isfinite(data).all()
        with target.with_suffix('.tmp').open('wb') as stream:np.savez(stream,links=data,stop=stop,**samples)
        target.with_suffix('.tmp').rename(target)
        print('LOAD',np.mean(np.array(samples['n'])[560:min(stop,860),:,2],axis=0),'Fxy peak',np.max(np.abs(np.array(samples['t'])[400:stop])),'tau',np.max(np.abs(np.array(samples['tau'])[400:stop])),flush=True)
        print('DONE',target.stem,'x,z',round(float(root[0]-edge),3),round(float(root[2]),3),'s',round(time.monotonic()-t,3),flush=True)
    for v,d in [(50,100),(50,92),(50,96),(50,104),(50,108),(30,100),(70,100)]:
        trial(['up',0,v,d,0])
    (out/'complete').write_text("7")
except BaseException:
    print(traceback.format_exc(),flush=True)
    raise
finally:
    if robot is not None:robot.close()
    app.close()
