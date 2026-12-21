"""Isaac Sim 6.2 CPU PhysX. No learned policy, pose tracking trick or ROS connection."""

from pathlib import Path
import os, sys, json, traceback, hashlib, time
from collections import defaultdict

ROOT = Path(__file__).resolve().parent
BASE = ROOT.parent / "classical_walk_v23"
sys.path.insert(0, str(BASE))
sys.path.insert(0, str(ROOT.parent / "navigation_room_noise_v19"))
sys.path.insert(0, str(ROOT.parents[2] / "work" / "go2_unitree_v22"))
sha = hashlib.sha256((BASE / "gait.py").read_bytes()).hexdigest()
assert sha == "6c1d31396c4e140420bf0cf43d407e8e741e496ccd5b96497b4ddb36e06525b2"
sys.path.insert(0, str(ROOT))
from_path = ROOT.parent / "foot_id_v27"
sys.path.insert(1, str(from_path))
from isaacsim import SimulationApp

app = SimulationApp({"headless": True})
try:
    import numpy as np
    import omni.usd
    from pxr import PhysxSchema, UsdPhysics
    from isaacsim.core.experimental.objects import GroundPlane
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.experimental.utils import stage as su, app as au
    from isaacsim.core.simulation_manager import SimulationManager as SM
    from isaacsim.robot.policy.examples.env_config import PolicyEnvConfig
    from isaacsim.robot.policy.examples.usd_props import spawn_policy_robot
    from isaacsim.storage.native import get_assets_root_path
    from gait import LEGS, DT, NEUTRAL, ik
    from robot_envelope import RobotEnvelope
    from pxr import UsdGeom, Gf
    from omni.physx import get_physx_scene_query_interface
    import score as reference

    from foot_control import FootTrot
    import design as xp
    import matching

    stage_id = int(os.environ.get("GO2_BALANCED", "0"))
    assert stage_id in (0, 1, 2)
    balanced = stage_id > 0
    batch = ("raw", "balanced", "recheck")[stage_id]
    import gait

    su.create_new_stage()
    su.set_stage_up_axis("Z")
    su.set_stage_units(meters_per_unit=1.0)
    GroundPlane("/World/Ground")
    stage = omni.usd.get_context().get_stage()
    for h in range(1, 51):
        box = UsdGeom.Cube.Define(stage, "/World/Step" + str(h))
        box.CreateSizeAttr(1.0)
        box.AddTranslateOp().Set(Gf.Vec3d(3.0, 4.0 * h, h * 0.005 - 0.25))
        box.AddScaleOp().Set(Gf.Vec3f(6.0, 3.8, 0.5 + h * 0.01))
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    assets = get_assets_root_path() + "/Isaac"
    usd = assets + "/IsaacLab/Robots/Unitree/Go2/go2.usd"
    # Reuse only physical properties, no runner, weights or policy callback.
    env = PolicyEnvConfig.from_file(assets + "/Samples/Policies/go2/physx_env.yaml")
    path = "/World/Go2"
    spawn_policy_robot(path, usd, env.spawn, env.newton_shape_defaults)
    origin = [-1.0, 0.0, 0.5]
    art = Articulation(
        path, positions=origin, orientations=[1.0, 0.0, 0.0, 0.0], reset_xform_op_properties=True
    )
    feet = [path + "/" + l + "_foot" for l in LEGS]
    for f in feet:
        PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(f)).CreateThresholdAttr().Set(0.0)
    floor = [
        str(p.GetPath())
        for p in stage.Traverse()
        if str(p.GetPath()).startswith("/World/Ground") and p.HasAPI(UsdPhysics.CollisionAPI)
    ]
    assert len(floor) == 1
    SM.setup_simulation(dt=DT, device="cpu")
    au.play()
    app.update()
    sim = SM.get_physics_simulation_view()
    view = sim.create_articulation_view(art.paths)
    links = list(view.link_paths[0])
    assert links[0] == path + "/base"
    names = list(view.shared_metatype.dof_names)
    assert names == [l + "_" + j + "_joint" for j in ("hip", "thigh", "calf") for l in LEGS]
    art.switch_dof_control_mode("effort")
    art.set_dof_gains([0.0] * 12, [0.0] * 12)
    assert all(np.max(abs(k.numpy())) == 0 for k in art.get_dof_gains())
    art.set_dof_max_efforts([23.4] * 12)
    inertia = env.joint_properties(names).armature
    if all(i is not None for i in inertia):
        art.set_dof_armatures(list(inertia))
    lo, hi = [a.numpy()[0].reshape(3, 4).T.copy() for a in art.get_dof_limits()]
    cv = sim.create_rigid_contact_view(
        feet,
        filter_patterns=[floor + ["/World/Step" + str(i) for i in range(1, 13)] for f in feet],
        max_contact_data_count=256,
    )
    order = [
        next(i for i, p in enumerate(cv.sensor_paths) if str(p) == f or str(p).startswith(f + "/"))
        for f in feet
    ]
    mass = float(view.get_masses().numpy().sum())
    ids = [links.index(f) for f in feet]
    com = view.get_coms().numpy()[0, ids, :3].copy()
    print("SETUP", mass, art.paths, inertia, lo[0], hi[0], flush=True)
    meta = dict(
        usd=usd,
        dt=DT,
        mass=mass,
        links=links,
        feet=ids,
        com=com.tolist(),
        names=names,
        lo=lo.tolist(),
        hi=hi.tolist(),
        armatures=art.get_dof_armatures().numpy().tolist(),
    )

    assert reference.meta["dt"] == DT and abs(mass - 15.019) < 0.0001
    geo = RobotEnvelope(stage, sim, art.paths).metadata()
    assert json.loads(json.dumps(geo)) == reference.geom
    query = get_physx_scene_query_interface()

    def height(x, y):
        hits = []

        def hit(shape):
            if not str(shape.collision).startswith("/World/Go2/"):
                hits.append(1.0 - float(shape.distance))
            return True

        query.raycast_all((x, y, 1.0), (0.0, 0.0, -1.0), 2.0, hit)
        return max(hits)

    probes = {str(h): [height(x, 4.0 * h) for x in [-0.01, 0.01, 5.99, 6.01]] for h in range(51)}
    for k, z in probes.items():
        assert np.allclose(z, reference.meta["surface_m"][k], atol=0.0001), (k, z)
    meta.update(sha=sha, geometry=geo, surface_m=probes)
    meta["hashes"] = {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in (
            Path(__file__),
            ROOT / "design.py",
            from_path / "foot_control.py",
            Path(reference.__file__),
        )
    }
    if balanced:
        meta["hashes"]["matching.py"] = hashlib.sha256((ROOT / "matching.py").read_bytes()).hexdigest()
        (ROOT / batch).mkdir(exist_ok=True)
    scene = ROOT / (batch + "_scene.json" if balanced else "scene.json")
    if scene.exists():
        assert json.loads(scene.read_text()) == json.loads(json.dumps(meta))
    else:
        scene.write_text(json.dumps(meta, indent=2))
    (ROOT / "raw").mkdir(exist_ok=True)

    def reset(p, v, q, qd):
        art.set_world_poses(positions=[p[:3].tolist()], orientations=[p[[6, 3, 4, 5]].tolist()])
        art.set_velocities(linear_velocities=[v[:3].tolist()], angular_velocities=[v[3:].tolist()])
        art.set_dof_positions(q.T.flatten().astype(np.float32))
        art.set_dof_velocities(qd.T.flatten().astype(np.float32))
        art.set_dof_velocity_targets(np.zeros(12, np.float32))
        art.set_dof_efforts(np.zeros(12, np.float32))
        sim.update_articulations_kinematic()

    def branch(h, k, state, u):
        p, v, q, qd, last, trim = state
        # Separate the collision shapes before restoring, clearing the prior branch's contact.
        reset(np.array([-1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]), np.zeros(6), ik(NEUTRAL), np.zeros((4, 3)))
        for _ in range(4):
            SM.step()
        assert not cv.get_normal_contact_force_matrix(DT).numpy().any()
        reset(p, v, q, qd)
        ctl = FootTrot(mass, lo, hi)
        ctl.last = last.copy()
        ctl.trim = trim
        log = defaultdict(list)
        for r in range(-xp.WARM, xp.END + 1):
            pose = view.get_link_transforms().numpy()[0].copy()
            base = pose[0].copy()
            base[1] -= 4.0 * h
            vel = view.get_link_velocities().numpy()[0, 0].copy()
            q = view.get_dof_positions().numpy()[0].reshape(3, 4).T.copy()
            qd = view.get_dof_velocities().numpy()[0].reshape(3, 4).T.copy()
            if r >= -3:
                normal = cv.get_normal_contact_force_matrix(DT).numpy().reshape(4, 13, 3)[order].copy()
                for key, value in dict(
                    pose=pose,
                    vel=vel,
                    q=q,
                    qd=qd,
                    normal=normal.sum(1),
                    step=normal[:, h] if h else np.zeros_like(normal[:, 0]),
                    last=ctl.last,
                    trim=ctl.trim,
                ).items():
                    log[key].append(value)
            if r == xp.END:
                break
            cmd = ctl.step(
                (k + r - 400) * DT,
                0.50,
                10.0,
                0.0,
                base,
                vel,
                q,
                qd,
                offsets=u.reshape(4, 3) * 0.001 if r >= 0 else None,
            )
            if r >= 0:
                log["applied"].append((cmd["target"] - cmd["nominal"]).ravel() * 1000)
                log["nominal"].append(cmd["nominal"])
                log["tau"].append(cmd["tau"])
                log["sat"].append(cmd["saturated"])
            art.set_dof_efforts(cmd["tau"].T.flatten().astype(np.float32))
            SM.step()
        return log

    def run(h, d, k, channels):
        key = (h, d, k)
        file = matching.repeat_file(key, stage_id) if balanced else xp.file(*key)
        periods = matching.repeat_spec(key, channels, stage_id) if balanced else 1
        if balanced and periods == 1:
            return
        if file.exists():
            return
        start = time.monotonic()
        src = xp.source(h, d)
        with np.load(src) as z:
            assert k + xp.END < int(z["stop"])
            i = k - xp.WARM
            vel = z["vel"]
            trim = 0.0
            for j in range(400, i):
                g = gait.smooth((j - 400) * DT / 0.8)
                trim = np.clip(trim + 1.6 * DT * g * (0.50 * g - vel[j, 0]), -0.09, 0.12)
            state = z["links"][i - 1, 0], vel[i], z["q"][i], z["qd"][i], z["ref"][i - 1], trim
            baseline = z["normal"][k - 3 : k + 1].mean(0)
            pose = z["links"][k - 1]
        u = np.repeat(xp.actions(channels), periods, axis=0)
        data = defaultdict(list)
        # Prime the same broadphase pairs once before recording either direction.
        branch(h, k, state, u[0])
        for x in u:
            for key, series in branch(h, k, state, x).items():
                data[key].append(series)
        data = {key: np.stack(series) for key, series in data.items()}
        mismatch = [
            key
            for key in ("pose", "q", "qd", "vel", "normal", "last", "trim")
            if np.any(data[key][:, :4] != data[key][0, :4])
        ]
        zero = [key for key, v in data.items() if not np.array_equal(v[0], v[-1])]
        f = data["normal"][0, :4].mean(0)
        mm = abs(data["pose"][0, 3, :, :3] - pose[:, :3]).max() * 1000
        if balanced:
            subset = matching.cohort(dict(inputs=u, **data), len(xp.actions(channels)))
            print("MATCH", h, d, k, periods, subset[0] if subset is not None else "excluded", flush=True)
        print(
            "CASE",
            h,
            d,
            k,
            len(u),
            "pre",
            mismatch,
            "zero",
            zero,
            "mm",
            round(float(mm), 4),
            "N",
            round(float(abs(f - baseline).max()), 3),
            "s",
            round(time.monotonic() - start, 2),
            flush=True,
        )
        with file.with_suffix(".tmp").open("wb") as stream:
            np.savez(
                stream,
                h=h,
                d=d,
                k=k,
                inputs=u,
                source_sha=hashlib.sha256(src.read_bytes()).hexdigest(),
                **data,
            )
        file.with_suffix(".tmp").rename(file)

    schedule = xp.schedule()
    first = [(0, 100, 948), (10, 100, 972), (11, 96, 856), (8, 96, 1028)]
    for key in dict.fromkeys(first + list(schedule)):
        run(*key, schedule[key])
    print("COMPLETE", len(schedule), flush=True)
except BaseException:
    print(traceback.format_exc(), flush=True)
    raise
finally:
    app.close()
