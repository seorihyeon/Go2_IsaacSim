"""Native Go2 goal-free response data; no ROS/Nav2/real-robot connection."""
from pathlib import Path
import sys,json,time,math,csv,traceback
ROOT=Path(__file__).resolve().parent
from isaacsim import SimulationApp
app=SimulationApp({'headless':True});robot=None;start=time.monotonic()
try:
    import numpy as np
    import omni.usd
    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.experimental.objects import GroundPlane
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.robot.policy.examples import RobotPolicyRunner,get_go2_spec
    from robot_envelope import RobotEnvelope
    stage_utils.create_new_stage();stage_utils.set_stage_up_axis('Z');stage_utils.set_stage_units(meters_per_unit=1.)
    GroundPlane('/World/Ground',colors=[.71,.72,.70],templates=None)
    robot=RobotPolicyRunner(get_go2_spec(),prim_path='/World/Go2',position=[0.,0.,.5]);robot.spawn()
    SimulationManager.setup_simulation(dt=robot.physics_dt,device='cpu');app_utils.play();app.update()
    robot.restart_from_default_state([0.,0.,0.])
    envelope=RobotEnvelope(omni.usd.get_context().get_stage(),SimulationManager.get_physics_simulation_view(),robot.articulation.paths)
    metadata_path=ROOT/'data/collision_geometry.json';metadata_text=json.dumps(envelope.metadata(),indent=2)
    if metadata_path.exists():assert json.loads(metadata_path.read_text())==envelope.metadata()
    else:metadata_path.write_text(metadata_text,encoding='utf-8')
    def pose():
        p,q=robot.articulation.get_world_poses();p,q=np.asarray(p.numpy())[0],np.asarray(q.numpy())[0]
        w,x,y,z=map(float,q);yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        roll=math.atan2(2*(w*x+y*z),1-2*(x*x+y*y));pitch=math.asin(max(-1.,min(1.,2*(w*y-z*x))))
        return np.array([p[0],p[1],yaw]),float(roll),float(pitch),float(p[2])
    protocol=json.loads((ROOT/'data_protocol.json').read_text())
    for i,episode in enumerate(protocol['episodes']):
        if episode['name'] not in protocol['collection_episodes']:continue
        folder=ROOT/'data'/episode['name']
        if (folder/'result.json').exists():continue
        assert not folder.exists();folder.mkdir()
        robot.restart_from_default_state([0.,0.,0.]);previous,*_=pose();states=[];poses=[];links=[];bounds=[];rows=[]
        for k,value in enumerate(episode['commands']):
            command=np.array(value,dtype=np.float32)
            for _ in range(20):SimulationManager.step();robot.step(robot.physics_dt,command)
            current,roll,pitch,height=pose();difference=current-previous;difference[2]=(difference[2]+math.pi)%(2*math.pi)-math.pi
            c,s=math.cos(current[2]),math.sin(current[2]);velocity=[(c*difference[0]+s*difference[1])/.1,(-s*difference[0]+c*difference[1])/.1,difference[2]/.1]
            state=[*velocity,roll,pitch,height];b,root,l,world=envelope.sample()
            states.append(state);poses.append(current);links.append(l.astype(np.float32));bounds.append(b)
            rows.append(dict(t=(k+1)*.1,x=current[0],y=current[1],yaw=current[2],vx=velocity[0],vy=velocity[1],wz=velocity[2],roll=roll,pitch=pitch,height=height,
                applied_vx=value[0],applied_vy=value[1],applied_wz=value[2],body_xmin=b[0],body_xmax=b[1],body_ymin=b[2],body_ymax=b[3]))
            previous=current
        np.savez_compressed(folder/'episode.npz',states=np.array(states,dtype=np.float32),poses=np.array(poses,dtype=np.float64),
            commands=np.array(episode['commands'],dtype=np.float32),links=np.array(links,dtype=np.float32),bounds=np.array(bounds,dtype=np.float32))
        with (folder/'trace.csv').open('w',newline='',encoding='utf-8') as stream:
            writer=csv.DictWriter(stream,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
        report=dict(name=episode['name'],split=episode['split'],samples=len(rows),physics_steps=20*len(rows),fallen_after_settle=sum(abs(r['roll'])>.8 or abs(r['pitch'])>.8 or r['height']<.1 for r in rows if r['t']>=2.),
            wall_elapsed_s=time.monotonic()-start)
        (folder/'result.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print('DATA_EPISODE_DONE',i+1,len(protocol['episodes']),json.dumps(report),flush=True)
except BaseException:
    (ROOT/'work/data_error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise
finally:
    if robot is not None:robot.close()
    app.close()
