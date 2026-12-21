"""Render synchronized front RGB for archived Go2 scans and applied commands."""

import argparse
import csv
import gzip
import json
import math
from pathlib import Path
import time


SOURCE = Path(__file__).resolve().parents[2] / 'projects/isaac_go2_deepc/navigation_mppi_v5/results'
SCENES = ('baseline', 'pulled_chairs', 'blocked_main')
LIGHTS = {'bright': (1400.0, 6500.0), 'warm_dim': (550.0, 3900.0)}
FLOORS = {'concrete': (0.83, (0.44, 0.45, 0.43)), 'wood': (0.42, (0.43, 0.25, 0.12))}
WIDTH, HEIGHT = 160, 120
APERTURE_MM, FOCAL_MM = 20.955, 11.5
MOUNT_M, TILT_DEG = (0.24, 0.0, 0.09), -8.0


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')


def ticks(value):
    time_s = float(value)
    tick = round(10 * time_s)
    if not math.isclose(time_s, tick / 10, abs_tol=1e-6):
        raise ValueError(f'Expected a 10 Hz sample, got {time_s}')
    return tick


def load_trajectory(source, np):
    with (source / 'trace.csv').open(encoding='utf-8', newline='') as stream:
        state = list(csv.DictReader(stream))
    with gzip.open(source / 'scans.jsonl.gz', 'rt', encoding='utf-8') as stream:
        scans = [json.loads(line) for line in stream]
    tick = np.array([ticks(row['t']) for row in state], dtype=np.int64)
    if not np.array_equal(tick, [ticks(row['t']) for row in scans]) or (np.diff(tick) != 1).any():
        raise ValueError(f'Scan/trace timestamp mismatch in {source.name}')

    def columns(*names):
        return np.array([[float(row[name]) for name in names] for row in state], dtype=np.float64)

    pose = columns('x', 'y', 'height', 'roll', 'pitch', 'yaw')
    if not np.allclose(pose[:, [0, 1, 5]], [row['pose'] for row in scans], rtol=0, atol=1e-9):
        raise ValueError(f'Scan/trace pose mismatch in {source.name}')
    applied = columns('applied_vx', 'applied_vy', 'applied_wz')
    next_applied = np.zeros_like(applied)
    next_applied[:-1] = applied[1:]
    ranges = np.array([row['fused'] for row in scans], dtype=np.float32)
    if ranges.shape != (len(state), 721) or not np.isfinite(ranges).all() or (ranges < 0).any():
        raise ValueError(f'Invalid scan distances in {source.name}')
    return {
        'time_s': tick / 10,
        'pose_xyz_rpy': pose,
        'observed_body_velocity': columns('vx', 'vy', 'wz'),
        'applied_previous_interval': applied,
        'applied_next_interval': next_applied,
        'has_next_observation': np.arange(len(state)) < len(state) - 1,
        'clearance_m': columns('clearance')[:, 0],
        'scan_m': ranges,
        'scan_angle_min_rad': np.array([row['angle_min'] for row in scans]),
    }


def write_wood_texture(path, np, Image):
    rng = np.random.default_rng(430)
    y, x = np.indices((512, 512), dtype=np.float32)
    bands = (y // 128).astype(np.intp)
    grain = (np.sin(y * 0.69 + 1.2 * np.sin(x * 0.035)) * 0.055
             + np.sin(y * 1.92 + x * 0.041) * 0.027)
    seams = ((y % 128) < 3) | (((x + bands * 128) % 512) < 3)
    tone = 1 + grain + rng.normal(0, .018, x.shape) + np.array([-.11, .04, .10, -.01])[bands]
    rgb = np.array([163., 113., 72.]) * np.where(seams, 0.43, tone)[..., None]
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8)).save(path)


def prepare_stage(source, texture):
    import omni.usd
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade

    context = omni.usd.get_context()
    if not context.new_stage():
        raise RuntimeError('Unable to create the recording stage')
    stage = context.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    snapshot = (source / 'scene_snapshot.usda').as_posix()
    geometry = json.loads((source / 'scene_geometry.json').read_text(encoding='utf-8'))
    UsdGeom.Xform.Define(stage, '/World')
    for name in ('Ground', *(component['name'] for component in geometry['components'])):
        path = f'/World/{name}'
        prim = stage.DefinePrim(path)
        if not prim.GetReferences().AddReference(snapshot, Sdf.Path(path)) or not prim.GetTypeName():
            raise RuntimeError(f'Unable to restore {path} from the original scene')

    light = UsdLux.DomeLight.Define(stage, '/World/Light').LightAPI()
    light.CreateEnableColorTemperatureAttr(True)
    floor = stage.GetPrimAtPath('/World/Ground/geom')
    UsdGeom.PrimvarsAPI(floor).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, 'vertex').Set(
        [Gf.Vec2f(*uv) for uv in [(0, 0), (50, 0), (50, 50), (0, 50)]]
    )
    materials = {}
    for name, (roughness, color) in FLOORS.items():
        path = f'/World/Materials/{name}'
        material = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path + '/Surface')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
        shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.0)
        diffuse = shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f)
        diffuse.Set(Gf.Vec3f(*color))
        if name == 'wood':
            uv = UsdShade.Shader.Define(stage, path + '/UV')
            uv.CreateIdAttr('UsdPrimvarReader_float2')
            uv.CreateInput('varname', Sdf.ValueTypeNames.String).Set('st')
            uv.CreateOutput('result', Sdf.ValueTypeNames.Float2)
            sampler = UsdShade.Shader.Define(stage, path + '/Texture')
            sampler.CreateIdAttr('UsdUVTexture')
            sampler.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(texture.as_posix()))
            sampler.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
            sampler.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('repeat')
            sampler.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('repeat')
            sampler.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(), 'result')
            sampler.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
            diffuse.ConnectToSource(sampler.ConnectableAPI(), 'rgb')
        shader.CreateOutput('surface', Sdf.ValueTypeNames.Token)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        materials[name] = material

    camera = UsdGeom.Camera.Define(stage, '/World/FrontCamera')
    camera.CreateHorizontalApertureAttr(APERTURE_MM)
    camera.CreateVerticalApertureAttr(APERTURE_MM * HEIGHT / WIDTH)
    camera.CreateFocalLengthAttr(FOCAL_MM)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.05, 30.0))
    transform = camera.MakeMatrixXform()
    return camera.GetPath(), transform, light, UsdShade.MaterialBindingAPI.Apply(floor), materials


def move_camera(transform, pose, np):
    from pxr import Gf

    x, y, z, roll, pitch, yaw = pose
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rotation = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    tilt = math.radians(TILT_DEG)
    position = np.array([x, y, z]) + rotation @ MOUNT_M
    target = position + rotation @ np.array([math.cos(tilt), 0, math.sin(tilt)])
    up = rotation[:, 2]
    view = Gf.Matrix4d(1).SetLookAt(Gf.Vec3d(*position), Gf.Vec3d(*target), Gf.Vec3d(*up))
    transform.Set(view.GetInverse())


def run_scene(source, output, texture, pilot, np, Image):
    import omni.replicator.core as rep

    episode = output / source.name
    episode.mkdir()
    data = load_trajectory(source, np)
    count = len(data['time_s'])
    indices = np.linspace(count // 4, 3 * count // 4, 3, dtype=int) if pilot else np.arange(count)
    if pilot:
        data['has_next_observation'][:] = False
    np.savez_compressed(episode / 'telemetry.npz', **{key: value[indices] for key, value in data.items()})
    camera, transform, light, binding, materials = prepare_stage(source, texture)
    product = rep.create.render_product(str(camera), (WIDTH, HEIGHT))
    annotator = rep.AnnotatorRegistry.get_annotator('rgb')
    annotator.attach([product])
    variants = {}
    previews = []
    try:
        for light_name, (intensity, temperature) in LIGHTS.items():
            light.CreateIntensityAttr().Set(intensity)
            light.CreateColorTemperatureAttr().Set(temperature)
            for floor_name, material in materials.items():
                binding.Bind(material)
                name = f'{light_name}_{floor_name}'
                path = episode / f'{name}.npy'
                frames = np.lib.format.open_memmap(path, mode='w+', dtype=np.uint8,
                                                   shape=(len(indices), HEIGHT, WIDTH, 3))
                start = time.monotonic()
                preview_index = len(indices) // 2
                for frame_index, index in enumerate(indices):
                    move_camera(transform, data['pose_xyz_rpy'][index], np)
                    rep.orchestrator.step(rt_subframes=6 if frame_index == 0 else 2, delta_time=0)
                    rgb = annotator.get_data()
                    rgb = np.asarray(rgb['data'] if isinstance(rgb, dict) else rgb)
                    if rgb.shape not in {(HEIGHT, WIDTH, 3), (HEIGHT, WIDTH, 4)}:
                        raise RuntimeError(f'Invalid RGB shape at {name} #{frame_index}: {rgb.shape}')
                    frames[frame_index] = rgb[:, :, :3]
                    if frame_index == preview_index:
                        previews.append((name, Image.fromarray(frames[frame_index].copy())))
                    if not (frame_index + 1) % 100:
                        print(f'CAPTURE {episode.name} {name} {frame_index + 1}/{len(indices)}', flush=True)
                frames.flush()
                del frames
                variants[name] = {'rgb': path.name, 'light_intensity': intensity,
                                  'light_kelvin': temperature, 'floor_roughness': FLOORS[floor_name][0]}
                print(f'DONE {episode.name} {name} {len(indices)} frames {time.monotonic() - start:.1f}s', flush=True)
    finally:
        annotator.detach([product])
        product.destroy()

    from PIL import ImageDraw

    sheet = Image.new('RGB', (WIDTH * 4, (HEIGHT + 20) * 2), '#11161c')
    draw = ImageDraw.Draw(sheet)
    for index, (label, preview) in enumerate(previews):
        x, y = (index % 2) * WIDTH * 2, (index // 2) * (HEIGHT + 20)
        sheet.paste(preview.resize((WIDTH * 2, HEIGHT)), (x, y + 20))
        draw.text((x + 5, y + 3), label.replace('_', ' '), fill='white')
    sheet.save(episode / 'preview.png')
    write_json(episode / 'episode.json', {
        'source': source.relative_to(SOURCE).as_posix(), 'rows': len(indices),
        'source_rows': count, 'telemetry': 'telemetry.npz', 'variants': variants,
        'preview_time_s': data['time_s'][indices[len(indices) // 2]],
    })
    return episode.name


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--pilot', action='store_true')
    args, kit_args = parser.parse_known_args()
    output = args.output.resolve()
    output.mkdir(parents=True)
    from isaacsim import SimulationApp

    app = SimulationApp({'headless': True, 'renderer': 'RaytracedLighting', 'extra_args': kit_args})
    try:
        import numpy as np
        import omni.replicator.core as rep
        from PIL import Image

        rep.orchestrator.set_capture_on_play(False)
        texture = output / 'wood_floor.png'
        write_wood_texture(texture, np, Image)
        scenes = SCENES[:1] if args.pilot else SCENES
        episodes = [run_scene(SOURCE / f'final1_mppi_room_{scene}',
                              output, texture, args.pilot, np, Image) for scene in scenes]
        write_json(output / 'dataset.json', {
            'episodes': episodes, 'pilot': args.pilot, 'source_root': SOURCE.as_posix(),
            'source_hz': 10, 'rgb_shape': [HEIGHT, WIDTH, 3],
            'camera': {'mount_xyz_m': MOUNT_M, 'pitch_deg': TILT_DEG,
                       'focal_length_mm': FOCAL_MM, 'horizontal_aperture_mm': APERTURE_MM},
            'capture': 'Fixed-pose RGB replay from archived simulator motion, with static geometry.',
            'camera_scope': 'Approximate rigid front mount. Robot body and report markers are outside the render stage.',
            'split_group': 'episode source; keep appearance variants of a trajectory in the same split',
        })
    finally:
        app.close()


if __name__ == '__main__':
    main()
