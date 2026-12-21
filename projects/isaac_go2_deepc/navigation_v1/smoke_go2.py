"""Native Go2 policy deployment check; no robot networking or ROS startup."""
from pathlib import Path
import argparse
import json
import time
import traceback

parser = argparse.ArgumentParser()
parser.add_argument('--output', type=Path, required=True)
args, kit_args = parser.parse_known_args()
args.output.mkdir(parents=True, exist_ok=True)
from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'width': 960, 'height': 640,
                     'renderer': 'RaytracedLighting', 'extra_args': kit_args})
record = {'success': False, 'physics_engine': 'physx', 'real_robot_access': False}
began = time.monotonic()
robot = None
try:
    import numpy as np
    import omni.replicator.core as rep
    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.experimental.objects import GroundPlane, DomeLight
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.robot.policy.examples import RobotPolicyRunner, get_go2_spec
    stage_utils.create_new_stage()
    stage_utils.set_stage_up_axis('Z')
    stage_utils.set_stage_units(meters_per_unit=1.)
    GroundPlane('/World/Ground')
    light = DomeLight('/World/Light')
    light.set_intensities(1200)
    robot = RobotPolicyRunner(get_go2_spec(), prim_path='/World/Go2', position=[0, 0, .5])
    print('GO2_SPAWN_BEGIN', flush=True)
    robot.spawn()
    print('GO2_SPAWN_COMPLETE', flush=True)
    SimulationManager.setup_simulation(dt=robot.physics_dt, device='cpu')
    RenderingManager.set_dt(.02)
    app_utils.play()
    app.update()
    robot.restart_from_default_state([0., 0., 0.])
    rows = []
    steps = round(10 / robot.physics_dt)
    for k in range(steps):
        t = k * robot.physics_dt
        command = np.array([0. if t < 2 else .5, 0., 0. if t < 7 else .35], dtype=np.float32)
        SimulationManager.step()
        robot.step(robot.physics_dt, command)
        if k % 10 == 0:
            pos, quat = robot.articulation.get_world_poses()
            pos = np.asarray(pos.numpy())[0].tolist()
            quat = np.asarray(quat.numpy())[0].tolist()
            rows.append({'t': t, 'position': pos, 'quaternion_wxyz': quat})
            if not np.isfinite(pos).all(): raise RuntimeError('Nonfinite Go2 pose')
        if k % 4 == 0:
            RenderingManager.render()
        if k % 400 == 0: print('GO2_SMOKE', round(t, 2), pos, flush=True)
    camera = rep.create.camera(position=(5., 5., 4.), look_at=(1.5, 0., .2))
    product = rep.create.render_product(camera, (960, 640))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb')
    rgb.attach([product])
    rep.orchestrator.set_capture_on_play(True)
    for _ in range(30):
        SimulationManager.step()
        robot.step(robot.physics_dt, np.zeros(3, dtype=np.float32))
        RenderingManager.render()
    data = rgb.get_data()
    pixels = np.asarray(data['data'] if isinstance(data, dict) else data)
    if pixels.ndim != 3 or pixels[..., :3].std() < 1: raise RuntimeError('Camera image invalid')
    from PIL import Image
    Image.fromarray(pixels[..., :3].astype('uint8')).save(args.output / 'go2_smoke.png')
    start = np.asarray(rows[round(2 / (.005 * 10))]['position'])
    end = np.asarray(rows[-1]['position'])
    distance = float(np.linalg.norm(end[:2] - start[:2]))
    record.update(physics_dt=robot.physics_dt, trajectory=rows,
                  planar_displacement_m=distance, final_position=end.tolist())
    assert distance > .5, f'Go2 did not walk: {distance}'
    assert .15 < end[2] < .65, f'Go2 final height invalid: {end[2]}'
    record['success'] = True
except BaseException:
    record['error'] = traceback.format_exc()
    raise
finally:
    record['wall_seconds'] = time.monotonic() - began
    (args.output / 'smoke_result.json').write_text(json.dumps(record, indent=2) + '\n', encoding='utf-8')
    print('GO2_SMOKE_RESULT', json.dumps({k:v for k,v in record.items() if k != 'trajectory'}), flush=True)
    if robot is not None:
        try: robot.close()
        except Exception: pass
    app.close()
