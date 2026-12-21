"""Direct-command response sweep on a free floor, with identical robot/colliders.

Each command starts from a clean robot/policy reset. No new footprint is fitted.
The 200Hz link poses permit independent reconstruction of every trial.
"""
from pathlib import Path
import argparse,csv,json,math,traceback
parser=argparse.ArgumentParser();parser.add_argument('--profile',choices=['initial','extended','mixed','buffer'],default='initial');args,_=parser.parse_known_args()
HERE=Path(__file__).resolve().parent
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
robot=None
try:
    import numpy as np
    import omni.usd
    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.experimental.objects import GroundPlane
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.robot.policy.examples import RobotPolicyRunner,get_go2_spec
    from robot_envelope import RobotEnvelope
    from footprint import safety_bounds
    stage_utils.create_new_stage();stage_utils.set_stage_up_axis('Z');stage_utils.set_stage_units(meters_per_unit=1.)
    GroundPlane('/World/Ground')
    robot=RobotPolicyRunner(get_go2_spec(),prim_path='/World/Go2',position=[0.,0.,.5]);robot.spawn()
    SimulationManager.setup_simulation(dt=robot.physics_dt,device='cpu')
    app_utils.play();app.update();robot.restart_from_default_state([0.,0.,0.])
    envelope=RobotEnvelope(omni.usd.get_context().get_stage(),SimulationManager.get_physics_simulation_view(),robot.articulation.paths)
    folder=HERE/'results'/('response_sweep' if args.profile=='initial' else 'response_'+args.profile);folder.mkdir(exist_ok=False)
    (folder/'collision_geometry.json').write_text(json.dumps(envelope.metadata(),indent=2)+'\n',encoding='utf-8')
    commands=json.loads((HERE/'response_protocols.json').read_text(encoding='utf-8'))[args.profile]
    protocol=[dict(repetition=rep,**command) for rep in [1,2] for command in (commands if rep==1 else list(reversed(commands)))]
    (folder/'protocol.json').write_text(json.dumps(dict(trials=protocol,settle_s=2,drive_s=4,stop_s=2,limits=safety_bounds(),
       scope='Isaac native Go2 provided RL policy, no hardware',reset='robot and policy reset to default per command',
       note='Envelope checked during drive/stop, settling excluded. No bounds fitted or enlarged.'),indent=2)+'\n',encoding='utf-8')
    for trial in protocol:
        target=folder/f"r{trial['repetition']}_{trial['name']}";target.mkdir()
        robot.restart_from_default_state([0.,0.,0.]);rows=[];all_links=[]
        for phase,seconds,command in [('settle',2.,[0.,0.,0.]),('drive',4.,[trial['vx'],trial['vy'],trial['wz']]),('stop',2.,[0.,0.,0.])]:
            for _ in range(round(seconds/robot.physics_dt)):
                SimulationManager.step();robot.step(robot.physics_dt,np.array(command,dtype=np.float32))
                bounds,root,links,world=envelope.sample()
                x,y,z,w=root[3:7];yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
                rows.append(dict(t=(len(rows)+1)*robot.physics_dt,phase=phase,x=root[0],y=root[1],height=root[2],yaw=yaw,
                   xmin=bounds[0],xmax=bounds[1],ymin=bounds[2],ymax=bounds[3],command_vx=command[0],command_vy=command[1],command_wz=command[2]))
                all_links.append(links.astype(np.float32))
        with (target/'trace.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
        np.savez_compressed(target/'link_transforms.npz',transforms=np.asarray(all_links))
        print('SWEEP_COMPLETED',trial,flush=True)
except BaseException:
    print(traceback.format_exc(),flush=True);raise
finally:
    if robot is not None:robot.close()
    app.close()
