"""Measure a swept collision envelope before setting navigation geometry."""
from pathlib import Path
import csv,json,math,traceback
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
    stage_utils.create_new_stage();stage_utils.set_stage_up_axis('Z');stage_utils.set_stage_units(meters_per_unit=1.)
    GroundPlane('/World/Ground')
    robot=RobotPolicyRunner(get_go2_spec(),prim_path='/World/Go2',position=[0.,0.,.5]);robot.spawn()
    SimulationManager.setup_simulation(dt=robot.physics_dt,device='cpu')
    app_utils.play();app.update();robot.restart_from_default_state([0.,0.,0.])
    print('LIVE_ARTICULATION_PATHS',robot.articulation.paths,flush=True)
    envelope=RobotEnvelope(omni.usd.get_context().get_stage(),SimulationManager.get_physics_simulation_view(),robot.articulation.paths)
    folder=HERE/'results/maneuver';folder.mkdir(exist_ok=False)
    (folder/'collision_geometry.json').write_text(json.dumps(envelope.metadata(),indent=2)+'\n',encoding='utf-8')
    phases=[('settle',2.,0.,0.,0.),('stand',1.,0.,0.,0.),
            ('left',3.,0.,.2,0.),('stop_left',1.,0.,0.,0.),
            ('right',3.,0.,-.2,0.),('stop_right',1.,0.,0.,0.),
            ('reverse',3.,-.1,0.,0.),('stop_reverse',1.,0.,0.,0.),
            ('diagonal_left',3.,.22360679775,.2,0.),('stop_diagonal',1.,0.,0.,0.),
            ('diagonal_right',3.,.22360679775,-.2,0.),('stop',1.,0.,0.,0.)]
    rows=[];all_links=[]
    for phase,seconds,vx,vy,wz in phases:
        command=np.array([vx,vy,wz],dtype=np.float32)
        for _ in range(round(seconds/robot.physics_dt)):
            SimulationManager.step();robot.step(robot.physics_dt,command)
            bounds,root,links,world_bounds=envelope.sample()
            rows.append(dict(t=len(rows)*robot.physics_dt,phase=phase,
                             xmin=bounds[0],xmax=bounds[1],ymin=bounds[2],ymax=bounds[3],
                             world_zmin=bounds[4],world_zmax=bounds[5],command_vx=vx,command_vy=vy,command_wz=wz,
                             root_x=root[0],root_y=root[1],root_z=root[2]))
            all_links.append(links.astype(np.float32))
        print('CALIBRATION_PHASE',phase,rows[-1],flush=True)
    valid=[r for r in rows if r['phase']!='settle']
    observed=[min(r['xmin'] for r in valid),max(r['xmax'] for r in valid),
              min(r['ymin'] for r in valid),max(r['ymax'] for r in valid)]
    # Include official standing dimensions around the base plus conservative measured
    # motion. Round outward in centimetres and retain2cm for untested motion.
    fitted=[-math.ceil(max(.35,-observed[0])*100)/100-.02,
             math.ceil(max(.35,observed[1])*100)/100+.02,
            -math.ceil(max(.155,-observed[2])*100)/100-.02,
             math.ceil(max(.155,observed[3])*100)/100+.02]
    summary=dict(engine=robot.engine,physics_dt=robot.physics_dt,official_standing_m=[.70,.31,.40],
                 official_source='https://www.unitree.com/go2/',observed_swept_bounds_m=observed,
                 fitted_bounds_m=fitted,model_allowance_m=.02,planning_padding_m=.03,phases=phases,
                 count=len(valid),colliders=len(envelope.shapes),
                 note='Simulation RL policy motion envelope; not a measurement of a physical robot')
    with (folder/'bounds.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    np.savez_compressed(folder/'link_transforms.npz',transforms=np.asarray(all_links))
    (folder/'summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    print('MEASURED_ENVELOPE',json.dumps(summary),flush=True)
except BaseException:
    print(traceback.format_exc(),flush=True)
    raise
finally:
    if robot is not None:robot.close()
    app.close()
