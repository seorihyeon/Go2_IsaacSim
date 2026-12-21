"""Go2 PhysX + physical scene raycasts + isolated Nav2; no real robot API."""
from pathlib import Path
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
from observation_noise import Observations, SETTINGS
from footprint import PROFILES,configuration,safety_bounds
from missions import MISSIONS,goals,start
import gzip

parser = argparse.ArgumentParser()
parser.add_argument('--scenario', choices=SCENARIOS, required=True)
parser.add_argument('--seed', type=int, default=0)
parser.add_argument('--output', type=Path, required=True)
from recovery import should_replan
parser.add_argument('--hold-probe',action='store_true')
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
          'real_robot_access': False, 'localization': 'biased and drifting planar pose with differentiated odometry',
          'scanner': f'721 rays x {len(HEIGHTS)} heights {HEIGHTS}, closest non-robot hit, nearest-height projection',
          'compute_scope': 'one observation token per physical0.1s; perturbed token pose/velocity; costmap publication freshness only; physics pauses for computing'}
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

    transport = socket.create_connection(('127.0.0.1', BRIDGE_PORT), timeout=10)
    transport.settimeout(30)
    stream = transport.makefile('rwb')

    def exchange(data):
        stream.write((json.dumps(data, allow_nan=False)+'\n').encode())
        stream.flush()
        line = stream.readline()
        if not line: raise RuntimeError('Navigation adapter disconnected')
        return json.loads(line)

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

    # Preserve the physical robot and room. Perturb the sensor boundary only.
    command = np.zeros(3, dtype=np.float32)
    previous, _, _, _ = pose()
    noise=Observations(args.seed,args.scenario,previous)
    record.update(noise=SETTINGS,noise_seeds=noise.seeds,initial_bias=noise.bias,initial_base=previous.tolist())
    goal_sent = False
    goal_index=0
    completed_waypoints=0
    goal_time = None
    arrived_hold = 0
    aborted_hold = 0
    recovery_events=[]
    record.update(replans=recovery_events,hold_probe=args.hold_probe)
    dt = .1
    status = 'timeout'
    for k in range(1200):
        t = (k + 1) * dt
        applied_command = command.copy()
        for j in range(round(dt / robot.physics_dt)):
            physical_step('navigation')
            if j % 4 == 0: RenderingManager.render()
        current, height, roll, pitch = pose()
        delta = current - previous
        delta[2] = (delta[2] + math.pi) % (2*math.pi) - math.pi
        ca, sa = math.cos(current[2]), math.sin(current[2])
        velocity = [(ca*delta[0]+sa*delta[1])/dt,
                    (-sa*delta[0]+ca*delta[1])/dt, delta[2]/dt]
        sensor_start=time.perf_counter()
        observation = scanner.capture(current)
        scan_ms=(time.perf_counter()-sensor_start)*1000
        observation.update(t=t,pose=current.tolist())
        measured,odom,ranges,drops=noise.step(current,observation['fused'])
        observation.update(reported_pose=measured,reported_ranges=ranges,drop_indices=drops)
        scans.append(observation)
        reply = exchange({'type':'step','t':t,'pose':measured,
                          'observation_id':k+1,'applied':applied_command.tolist(),
                          'velocity':odom,'body_state':[*odom,roll,pitch,height],'scan':ranges,'angle_min':observation['angle_min']})
        if not goal_sent and reply['ready'] and t >= 3:
            reply = exchange({'type':'goal','xy':route_goals[goal_index]})
            goal_sent = True
            goal_time = t
            print('NAV_GOAL_SENT', t, flush=True)
        if goal_sent and should_replan(reply,aborted_hold,len(recovery_events)):
            event=dict(t=t,pose=measured,true_pose=current.tolist(),goal=route_goals[goal_index],code=reply['error_code'],
                       paths_before=reply['path_count'],aborted_ticks=aborted_hold)
            reply=exchange({'type':'goal','xy':route_goals[goal_index]})
            event.update(paths_after=reply['path_count'],status=reply['state'])
            recovery_events.append(event)
            print('REPLAN',event,flush=True)
            aborted_hold=0
        if len(reply['path']) >= 2:
            points = [Gf.Vec3f(float(x), float(y), .025) for x,y in reply['path']]
            planned_curve.GetPointsAttr().Set(points)
            planned_curve.CreateCurveVertexCountsAttr([len(points)])
        raw_command = list(reply['command'])
        command = np.asarray(shape(raw_command,args.mode),dtype=np.float32)
        # Separate fault-injection trial only. The physical plant receives zero while the test brake is on.
        held=bool(args.hold_probe and goal_sent and t-goal_time<4.5-1e-7)
        if held:command[:]=0.
        gap = min(r['clearance'] for r in physics_rows[-round(dt/robot.physics_dt):])
        distance = float(np.linalg.norm(current[:2] - GOAL))
        active_distance=math.dist(measured[:2],route_goals[goal_index])
        row = dict(est_x=measured[0],est_y=measured[1],est_yaw=measured[2],odom_vx=odom[0],odom_vy=odom[1],odom_wz=odom[2],dropped=len(drops),test_hold=int(held),t=t,x=current[0],y=current[1],yaw=current[2],height=height,
                   roll=roll,pitch=pitch,vx=velocity[0],vy=velocity[1],wz=velocity[2],
                   raw_vx=raw_command[0],raw_vy=raw_command[1],raw_wz=raw_command[2],
                   command_vx=command[0],command_vy=command[1],command_wz=command[2],clearance=gap,
                   applied_vx=applied_command[0],applied_vy=applied_command[1],applied_wz=applied_command[2],
                   command_sequence=reply['command_sequence'],command_age_sim_s=reply['command_age_sim_s'],
                   sync_observation_id=reply.get('sync_observation_id',0),sync_kind=reply.get('sync_kind','missing'),
                   sync_status=(reply.get('sync_result') or [0,0,0,0,0,-1])[5],
                   adapter_wait_wall_ms=reply['wait_wall_ms'],
                   goal_distance=distance,state=reply['state'],path_count=reply['path_count'],
                   navigation_error_code=reply['error_code'],
                   waypoint_index=goal_index,active_goal_distance=active_distance,
                   completed_waypoints=completed_waypoints,
                   scan_wall_ms=scan_ms,critic_active=int(reply.get('critic',[0,0,0,0])[1]) if reply['state']=='active' else 0,
                   critic_rear=int(reply.get('critic',[0,0,0,0])[2]) if reply['state']=='active' else 0,critic_blocked=int(reply.get('critic',[0,0,0,0])[3]))
        rows.append(row)
        if k % 10 == 0:
            image_data = movie_rgb.get_data()
            image_data = np.asarray(image_data['data'] if isinstance(image_data,dict) else image_data)
            if image_data.ndim == 3 and image_data.shape[:2] == (540,960) and image_data[::8,::8,:3].std() > 1:
                movie_frames.append(Image.fromarray(image_data[...,:3].astype('uint8')))
        if len(rows) >= 2:
            points = [Gf.Vec3f(float(r['x']), float(r['y']), .045) for r in rows[::3]]
            if len(points) >= 2:
                actual_curve.GetPointsAttr().Set(points)
                actual_curve.CreateCurveVertexCountsAttr([len(points)])
        if k % 50 == 0: print('NAV_PROGRESS', args.scenario, round(t,1),
                               current.tolist(), reply['state'], reply['path_count'], flush=True)
        if abs(roll) > .8 or abs(pitch) > .8 or height < .10:
            status='fallen';break
        if gap < 0.:
            status='footprint_overlap';break
        if any(r['envelope_violation'] for r in physics_rows[-round(dt/robot.physics_dt):]):
            status='envelope_violation';break
        arrived_hold = arrived_hold + 1 if goal_sent and reply['state'] == 'succeeded' and active_distance <= .35 else 0
        aborted_hold = aborted_hold + 1 if goal_sent and reply['state'] in ['aborted','rejected'] else 0
        if arrived_hold >= 11:  # First-to-last observed span is 1.0s at 10Hz.
            completed_waypoints+=1
            if goal_index==len(route_goals)-1:
                status='arrived';break
            goal_index+=1;arrived_hold=0;aborted_hold=0
            reply=exchange({'type':'goal','xy':route_goals[goal_index]})
            command[:]=0.
            print('NAV_WAYPOINT',goal_index,route_goals[goal_index],t,flush=True)
        if aborted_hold >= 20:
            status='navigation_failed'
            if reply['state'] == 'aborted' and reply['error_code'] == 208:
                status='no_route'
            break
        if not goal_sent and t > 25: raise RuntimeError('Nav2 action server not ready')
        previous = current
    command[:] = 0.
    for _ in range(round(1 / robot.physics_dt)):
        physical_step('stopping_tail')
    exchange({'type':'save','name':args.output.name})
    stream.close()
    transport.close()
    camera = rep.create.camera(position=tuple(CAMERA_EYE), look_at=tuple(CAMERA_TARGET))
    product = rep.create.render_product(camera, (1280, 720))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb')
    rgb.attach([product])
    rep.orchestrator.set_capture_on_play(True)
    for _ in range(30):
        physical_step('capture_tail')
        RenderingManager.render()
    pixels = rgb.get_data()
    pixels = np.asarray(pixels['data'] if isinstance(pixels,dict) else pixels)
    Image.fromarray(pixels[...,:3].astype('uint8')).save(args.output/'scene.png')
    if movie_frames:
        movie_frames[0].save(args.output/'navigation.gif',save_all=True,
                             append_images=movie_frames[1:],duration=1000,loop=0)
    stage.GetRootLayer().Export(str(args.output/'scene_snapshot.usda'))
    if rows:
        record.update(status=status, goal_sent=goal_sent, goal_time=goal_time,
                      duration_s=rows[-1]['t'], final_distance_m=rows[-1]['goal_distance'],
                      minimum_footprint_clearance_m=min(r['clearance'] for r in rows),
                      max_abs_roll_rad=max(abs(r['roll']) for r in rows),
                      max_abs_pitch_rad=max(abs(r['pitch']) for r in rows),
                      path_publications=rows[-1]['path_count'],
                      max_abs_lateral_m=max(abs(r['y']) for r in rows),
                      physical_steps=len(physics_rows),navigation_physical_steps=len(rows)*round(dt/robot.physics_dt),
                      post_navigation_physical_steps=len(physics_rows)-len(rows)*round(dt/robot.physics_dt),
                      navigation_error_code=reply['error_code'], navigation_error_message=reply['error_message'],
                      completed_waypoints=completed_waypoints,
                      repeated_seed_note='seed initializes MPPI and separate observation streams; physical parameters fixed; exact per-frame noise hash is logged')
    else:
        record.update(status='no_navigation_samples',goal_sent=False)
    (args.output/'hit_paths.json').write_text(json.dumps(scanner.path_list),encoding='utf-8')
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
