from pathlib import Path
import sys,time,json,math,traceback
out = Path(__file__).resolve().parents[2] / "projects/isaac_go2_deepc/unitree_v22_pd"
wd=Path(__file__).parent
sys.path.insert(0,str(out.parent/'navigation_room_noise_v19'))
raw=out/'raw'
raw.mkdir(parents=True,exist_ok=True)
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
    (out/'physics.json').write_text(json.dumps(dict(dt=dt,policy='Unitree Go2 velocity v0',commit='746ccdfbd3ece0b5c0c9f4af103d6df28c343a1c',geometry=env.metadata(),surface_m=probes),indent=2))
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
    import hashlib
    sys.path.append(r'C:\isaacsim-6.2.0\exts\isaacsim.pip.onnx\pip_prebundle')
    import onnxruntime as ort, yaml
    for file,sha in [('policy.onnx','dd4a8d439f9c7cd858a61e9cdafb5de3236dddf6'),('policy.onnx.data','f0a7b3976c5a7f1f6f0bb8af45a96666b2c3b98d'),('deploy.yaml','3885e68600e1daf646eb699192243254c9eb2b7b')]:
        buf=(wd/file).read_bytes()
        assert hashlib.sha1(b'blob %d\0'%len(buf)+buf).hexdigest()==sha
    cfg=yaml.safe_load((wd/'deploy.yaml').read_text())
    options=ort.SessionOptions()
    options.intra_op_num_threads=1
    net=ort.InferenceSession(str(wd/'policy.onnx'),sess_options=options,providers=['CPUExecutionProvider'])
    assert net.get_inputs()[0].shape==[1,47] and net.get_outputs()[0].shape==[1,12]
    names=[leg+'_'+part+'_joint' for leg in ('FR','FL','RR','RL') for part in ('hip','thigh','calf')]
    assert labels==[names[i] for i in cfg['joint_ids_map']]
    art=robot.articulation
    print('Old gains', [k.numpy() for k in art.get_dof_gains()],flush=True)
    robot.close() # disconnect NVIDIA inference and any pre-physics torque callback
    art.switch_dof_control_mode('effort')
    art.set_dof_gains([0.]*12,[0.]*12)
    assert all(np.max(abs(k.numpy()))==0 for k in art.get_dof_gains())
    art.set_dof_max_efforts([23.4]*12)
    print('Limits',art.get_dof_max_efforts().numpy(),flush=True)
    def apply_torque(last):
        q=view.get_dof_positions().numpy()[0].copy()
        qd=view.get_dof_velocities().numpy()[0].copy()
        tau=25*(q0+scale*np.clip(last,-100,100)-q)-.5*qd
        limit=np.where(qd*tau>0,20.2,23.4)*np.clip((30-abs(qd))/16.5,0,1)
        art.set_dof_efforts(np.clip(tau,-limit,limit).astype(np.float32))
    q0=np.array(cfg['default_joint_pos'],np.float32)
    act=cfg['actions']['JointPositionAction']
    scale=np.array(act['scale'],np.float32)
    assert np.allclose(q0,act['offset'])
    period=cfg['observations']['gait_phase']['params']['period']
    assert dt==.005 and cfg['step_dt']==4*dt and env.root_link_index==0
    def control(tick,cmd,last):
        quat=view.get_link_transforms().numpy()[0,0,3:].copy()
        x,y,z,w=quat
        R=np.array([[1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)],
                    [2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)],
                    [2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)]],np.float32)
        q=view.get_dof_positions().numpy()[0].copy()
        qd=view.get_dof_velocities().numpy()[0].copy()
        omega=R@view.get_link_velocities().numpy()[0,0,3:]
        angle=2*math.pi*((tick*dt)%period)/period
        gait=[math.sin(angle),math.cos(angle)] if np.linalg.norm(cmd)>=.1 else [0,0]
        obs=np.concatenate((omega,-R[:,2],cmd,gait,q-q0,qd,last)).astype(np.float32)
        a=net.run(['actions'],{'obs':obs[None]})[0][0]
        assert np.isfinite(a).all()

        return a,obs
    def trial(key):
        direction,h,v,d,angle=key
        target=raw/('%s_%02d_%02d_%03d_%+03d.npz'%tuple(key))
        if target.exists():return
        edge=0 if direction=='up' else 6
        high=h*.01 if edge else 0
        a=math.radians(angle)
        origin=[edge-d*.01,h*4.,high+.5]
        art.reset_to_default_state()
        art.set_dof_positions(q0)
        art.set_dof_velocities(np.zeros(12,np.float32))
        art.set_dof_velocity_targets(np.zeros(12,np.float32))
        art.set_dof_efforts(np.zeros(12,np.float32))
        art.set_world_poses(positions=[origin],orientations=[[math.cos(a/2),0.,0.,math.sin(a/2)]])
        drive=np.array([v*.01,0.,0.],np.float32)
        t=time.monotonic()
        frames=[]
        from collections import defaultdict
        samples=defaultdict(list)
        SM.get_physics_simulation_view().update_articulations_kinematic()
        last,obs=control(0,zero,np.zeros(12,np.float32))
        samples['policy'].append(np.r_[obs,last])
        assert np.max(abs(obs[11:]))<.0001,obs
        for phase,seconds,cmd in [('settle',2.,zero),('drive',(d+55)/v+3.,drive),('stop',1.5,zero)]:
            for i in range(round(seconds/dt)):
                apply_torque(last)
                SM.step()
                if h==0:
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
                if (len(frames)+1)%4==0:
                    last,obs=control(len(frames)+1,cmd,last)
                    samples['policy'].append(np.r_[obs,last])
                f=view.get_link_transforms().numpy()[0].copy()
                frames.append(f)
                root=f[env.root_link_index]
                if phase=='drive' and (root[0]-edge>=.55 or root[3]**2+root[4]**2>.5 or abs(root[1]-origin[1])>1.4):break
            if phase=='settle':
                if h==0:print('SETTLED',root,flush=True)
                assert .15<root[2]-high<.40 and abs(root[0]-origin[0])<.16 and abs(root[1]-origin[1])<.10,(key,root)
            if phase=='drive':stop=len(frames)
        data=np.array(frames)
        assert np.isfinite(data).all()
        with target.with_suffix('.tmp').open('wb') as stream:np.savez(stream,links=data,stop=stop,**samples)
        target.with_suffix('.tmp').rename(target)
        if h==0:print('LOAD',np.mean(np.array(samples['n'])[560:min(stop,860),:,2],axis=0),'Fxy peak',np.max(np.abs(np.array(samples['t'])[400:stop])),'tau',np.max(np.abs(np.array(samples['tau'])[400:stop])),flush=True)
        print('DONE',target.stem,'x,z',round(float(root[0]-edge),3),round(float(root[2]),3),'s',round(time.monotonic()-t,3),flush=True)
    for dr,heights in [('up',range(8)),('down',range(1,15))]:
        for h in heights:trial([dr,h,50,100,0])
    for dr,heights in [('up',[0,1,2,3,4,5]),('down',range(1,14))]:
        for h in heights:
            for d in (92,96,104,108):trial([dr,h,50,d,0])
    (out/'complete').write_text(str(len(list(raw.glob('*.npz')))))
except BaseException:
    print(traceback.format_exc(),flush=True)
    raise
finally:
    if robot is not None:robot.close()
    app.close()
