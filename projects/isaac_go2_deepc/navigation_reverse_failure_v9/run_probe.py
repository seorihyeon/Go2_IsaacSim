"""Go2 PhysX + physical scene raycasts + isolated Nav2; no real robot API."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/"navigation_mppi_sync_v8"))
import argparse
import csv
import json
import math
import socket
import time
import traceback
from settings import BRIDGE_PORT
from control import MODES,shape
from layout import SCENARIOS, BOUNDS, START, GOAL, HEIGHTS, HEIGHT_BAND, CAMERA_EYE, CAMERA_TARGET, build_layout, safety_rectangles
from scanner import Scanner, audit
from footprint import PROFILES,configuration,safety_bounds
from missions import MISSIONS,goals,start
import gzip

parser = argparse.ArgumentParser()
parser.add_argument('--scenario', choices=SCENARIOS, required=True)
parser.add_argument('--seed', type=int, default=0)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--spec',type=Path,required=True)
parser.add_argument('--gui', action='store_true')
parser.add_argument('--mode', choices=MODES, default='existing')
parser.add_argument('--profile',choices=PROFILES,default='measured')
parser.add_argument('--mission',choices=MISSIONS,default='room')
args, kit_args = parser.parse_known_args()
planning=configuration(args.profile)
physical_bounds=safety_bounds()
route_goals=goals(args.mission)
START=start(args.mission)
GOAL=route_goals[-1]
args.output.mkdir(parents=True, exist_ok=False)
from isaacsim import SimulationApp
app = SimulationApp({'headless': not args.gui, 'width': 1280, 'height': 720,
                     'renderer': 'RaytracedLighting', 'extra_args': kit_args})
robot = None
rows = []
scans = []
physics_rows = []
link_frames = []
record = {'scenario': args.scenario, 'seed': args.seed, 'status': 'error',
          'mode':args.mode,'profile':args.profile,'mission':args.mission,'mission_goals':route_goals,
          'goal_contract': 'position only; final heading unconstrained',
          'real_robot_access': False, 'localization': 'exact simulated planar base pose',
          'scanner': f'721 rays x {len(HEIGHTS)} heights {HEIGHTS}, closest non-robot hit, nearest-height projection',
          'compute_scope': 'one observation token per physical0.1s; exact token pose/velocity; costmap publication freshness only; physics pauses for computing'}
start_wall = time.monotonic()
try:
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from omni.physx import get_physx_scene_query_interface
    from pxr import UsdGeom, UsdPhysics, Gf
    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.experimental.objects import GroundPlane, DomeLight
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.robot.policy.examples import RobotPolicyRunner, get_go2_spec
    from PIL import Image
    from runtime_geometry import ProxyMonitor
    from robot_envelope import RobotEnvelope
    stage_utils.create_new_stage()
    stage_utils.set_stage_up_axis('Z')
    stage_utils.set_stage_units(meters_per_unit=1.)
    GroundPlane('/World/Ground', colors=[.71,.72,.70], templates=None)
    DomeLight('/World/Light').set_intensities(1400)
    stage = omni.usd.get_context().get_stage()

    def box(name, center, size, color, collide=True, opacity=1.):
        prim = UsdGeom.Cube.Define(stage, '/World/' + name)
        prim.CreateSizeAttr(1.)
        translation = prim.AddTranslateOp()
        translation.Set(Gf.Vec3d(*center))
        prim.AddScaleOp().Set(Gf.Vec3f(*size))
        prim.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        prim.CreateDisplayOpacityAttr([float(opacity)])
        if collide: UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
        return translation

    components = build_layout(args.scenario)
    for component in components:
        box(component['name'], component['center'], component['size'], component['color'],
            collide=component['collide'], opacity=component['opacity'])
    rectangles = safety_rectangles(components)
    monitor = ProxyMonitor(rectangles,physical_bounds)
    (args.output/'scene_geometry.json').write_text(json.dumps({'components':components,
        'bounds':BOUNDS, 'start':START, 'goal':GOAL,
        'safety_bounds':physical_bounds,'planning_bounds':planning['bounds'],
        'planning_padding_m':planning['padding_m'],'profile':args.profile,
        'mission':args.mission,'mission_goals':route_goals,'live_geometry_logged':True,
        'projection_height_band':HEIGHT_BAND, 'sensor_heights':HEIGHTS,
        'route_cross_x':3.3, 'source_scale':'estimated from photo; not measured',
        'conditions':'static before goal; tables below .85m excluded operationally'},indent=2)+'\n',encoding='utf-8')
    box('Start', [*START,.015], [.5,.5,.03], [.2,.5,.9], False)
    box('Goal', [*GOAL,.015], [.5, .5, .03], [.1, .8, .25], False)
    planned_curve = UsdGeom.BasisCurves.Define(stage, '/World/PlannedPath')
    actual_curve = UsdGeom.BasisCurves.Define(stage, '/World/ActualPath')
    for curve, color in [(planned_curve, [.15, .55, 1.]), (actual_curve, [1., .1, .1])]:
        curve.CreateTypeAttr('linear')
        curve.CreateWidthsAttr([.035])
        curve.SetWidthsInterpolation(UsdGeom.Tokens.constant)
        curve.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    spec = get_go2_spec()
    robot = RobotPolicyRunner(spec, prim_path='/World/Go2', position=[*START,.5])
    robot.spawn()
    SimulationManager.setup_simulation(dt=robot.physics_dt, device='cpu')
    RenderingManager.set_dt(.02)
    app_utils.play()
    app.update()
    robot.restart_from_default_state([0., 0., 0.])

    def pose():
        p, q = robot.articulation.get_world_poses()
        p, q = np.asarray(p.numpy())[0], np.asarray(q.numpy())[0]
        w, x, y, z = map(float, q)
        yaw = math.atan2(2 * (w*z + x*y), 1 - 2*(y*y + z*z))
        roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
        pitch = math.asin(max(-1., min(1., 2*(w*y-z*x))))
        return np.array([p[0], p[1], yaw]), float(p[2]), roll, pitch

    for _ in range(round(2 / robot.physics_dt)):
        SimulationManager.step()
        robot.step(robot.physics_dt, np.zeros(3, dtype=np.float32))
    query = get_physx_scene_query_interface()
    scanner = Scanner(query)
    probe_pose = pose()[0]
    assert np.linalg.norm(probe_pose[:2]-START)<.2, f'Spawn not at entrance: {probe_pose}'
    record.update(start_xy=START, goal_xy=GOAL, initial_pose=probe_pose.tolist())
    envelope=RobotEnvelope(stage,SimulationManager.get_physics_simulation_view(),robot.articulation.paths)
    (args.output/'collision_geometry.json').write_text(json.dumps(envelope.metadata(),indent=2)+'\n',encoding='utf-8')
    sensor_audit = audit(scanner, probe_pose, components)
    (args.output/'sensor_audit.json').write_text(json.dumps(sensor_audit,indent=2)+'\n',encoding='utf-8')
    movie_camera = rep.create.camera(position=tuple(CAMERA_EYE), look_at=tuple(CAMERA_TARGET))
    if args.gui:
        from isaacsim.core.rendering_manager import ViewportManager
        ViewportManager.set_camera_view(ViewportManager.get_camera(),
                                        eye=CAMERA_EYE, target=CAMERA_TARGET)
    movie_product = rep.create.render_product(movie_camera, (960, 540))
    movie_rgb = rep.AnnotatorRegistry.get_annotator('rgb')
    movie_rgb.attach([movie_product])
    rep.orchestrator.set_capture_on_play(True)
    movie_frames = []

    def physical_step(phase):
        SimulationManager.step()
        robot.step(robot.physics_dt, command)
        subpose, subheight, subroll, subpitch = pose()
        body_bounds,root_transform,links,world_bounds=envelope.sample()
        assert np.allclose(root_transform[:3],[subpose[0],subpose[1],subheight],atol=1e-5),'Physical geometry root differs from navigation root'
        violation=any([body_bounds[0]<physical_bounds[0]-1e-5,
                       body_bounds[1]>physical_bounds[1]+1e-5,
                       body_bounds[2]<physical_bounds[2]-1e-5,
                       body_bounds[3]>physical_bounds[3]+1e-5])
        link_frames.append(links.astype(np.float32))
        physics_rows.append(dict(t=(len(physics_rows)+1)*robot.physics_dt,phase=phase,applied_vx=float(command[0]),applied_vy=float(command[1]),applied_wz=float(command[2]),x=subpose[0],y=subpose[1],
                                 yaw=subpose[2],height=subheight,roll=subroll,pitch=subpitch,
                                 clearance=monitor.gap(subpose),
                                 body_xmin=body_bounds[0],body_xmax=body_bounds[1],
                                 body_ymin=body_bounds[2],body_ymax=body_bounds[3],
                                 collider_world_xmin=world_bounds[0],collider_world_xmax=world_bounds[1],
                                 collider_world_ymin=world_bounds[2],collider_world_ymax=world_bounds[3],
                                 envelope_violation=int(violation)))

    spec=json.loads(args.spec.read_text(encoding='utf-8'))
    for phase,commands in [('prefix',spec['prefix']),('drive',spec['commands']),('stop',[[0.,0.,0.]]*20)]:
        if phase=='drive':
            bounds,root,links,world=envelope.sample()
            np.save(args.output/'branch_links.npy',links)
            record['branch_frame']=len(physics_rows);record['branch_pose']=pose()[0].tolist()
        stopped=False
        for value in commands:
            command=np.array(value,dtype=np.float32)
            for j in range(20):
                physical_step(phase)
                if j%4==0:RenderingManager.render()
            if phase=='drive' and (min(r['clearance'] for r in physics_rows[-20:])<0 or abs(physics_rows[-1]['roll'])>.8 or abs(physics_rows[-1]['pitch'])>.8 or physics_rows[-1]['height']<.1):
                stopped=True;break
        if phase=='drive':record['drive_stopped_for_collision_or_fall']=stopped
    record.update(status='probed',arm=spec['arm'],source=spec['source'],spec=str(args.spec),
        final_pose=pose()[0].tolist(),physical_steps=len(physics_rows),real_robot_access=False)
except BaseException:
    record['error'] = traceback.format_exc()
    raise
finally:
    if rows:
        with (args.output/'trace.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
        with gzip.open(args.output/'scans.jsonl.gz','wt',encoding='utf-8') as f:
            for observation in scans:
                f.write(json.dumps(observation)+'\n')
    if physics_rows:
        with (args.output/'physics_trace.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=physics_rows[0].keys());writer.writeheader();writer.writerows(physics_rows)
        np.savez_compressed(args.output/'link_transforms.npz',transforms=np.asarray(link_frames))
    record['wall_seconds']=time.monotonic()-start_wall
    (args.output/'result.json').write_text(json.dumps(record,indent=2)+'\n',encoding='utf-8')
    print('GO2_NAV_RESULT',json.dumps(record),flush=True)
    if robot is not None:
        try:robot.close()
        except Exception:pass
    app.close()
