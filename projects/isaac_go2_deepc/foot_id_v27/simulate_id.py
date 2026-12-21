"""Isaac Sim 6.2 CPU PhysX. No learned policy, pose tracking trick or ROS connection."""

from pathlib import Path
import sys, json, traceback, hashlib
from collections import defaultdict

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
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
    from foot_control import FootTrot, gait, V26
    from gait import LEGS, DT, NEUTRAL, ik, Trot, rpy
    import protocol as plan

    sys.path.insert(0, str(V26))
    import swing

    sys.path.pop(0)
    assert swing.gait is gait and Path(swing.__file__).parent == V26

    dest = ROOT / "raw"
    dest.mkdir(exist_ok=True)
    su.create_new_stage()
    su.set_stage_up_axis("Z")
    su.set_stage_units(meters_per_unit=1.0)
    GroundPlane("/World/Ground")
    stage = omni.usd.get_context().get_stage()
    assets = get_assets_root_path() + "/Isaac"
    usd = assets + "/IsaacLab/Robots/Unitree/Go2/go2.usd"
    # Reuse only physical properties, no runner, weights or policy callback.
    env = PolicyEnvConfig.from_file(assets + "/Samples/Policies/go2/physx_env.yaml")
    path = "/World/Go2"
    spawn_policy_robot(path, usd, env.spawn, env.newton_shape_defaults)
    origin = [-1.0, 0.0, 0.50]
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
        feet, filter_patterns=[floor for f in feet], max_contact_data_count=64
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
    meta["hashes"] = {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in (
            Path(gait.__file__),
            Path(swing.__file__),
            ROOT / "foot_control.py",
            ROOT / "protocol.py",
            Path(__file__),
        )
    }
    assert (
        meta["hashes"]["gait.py"] == "6c1d31396c4e140420bf0cf43d407e8e741e496ccd5b96497b4ddb36e06525b2"
    )
    assert (
        meta["hashes"]["swing.py"] == "15f67b7a55bf656ef23294cd9b17be33965dcef2c69587562ca2fb80b158890e"
    )
    scene = dest / "scene.json"
    if scene.exists():
        assert json.loads(scene.read_text()) == meta
    else:
        scene.write_text(json.dumps(meta, indent=2))

    def trial(name):
        path = dest / (name + ".npz")
        if path.exists():
            return
        print("START", name, flush=True)
        if name == "legacy":
            swing.install("box40")
            ctl = Trot(mass)
        else:
            gait.trajectory = swing.original
            gait.LIFT = 0.041
            ctl = FootTrot(mass, lo, hi)
        inputs = plan.signal(name)

        art.set_world_poses(positions=[origin], orientations=[[1.0, 0.0, 0.0, 0.0]])
        art.set_velocities(linear_velocities=[[0.0, 0.0, 0.0]], angular_velocities=[[0.0, 0.0, 0.0]])
        art.set_dof_positions(ik(NEUTRAL).T.flatten().astype(np.float32))
        art.set_dof_velocities(np.zeros(12, np.float32))
        art.set_dof_velocity_targets(np.zeros(12, np.float32))
        art.set_dof_efforts(np.zeros(12, np.float32))
        sim.update_articulations_kinematic()
        data = defaultdict(list)
        duration = plan.DURATION * DT
        for k in range(plan.TOTAL):
            tick = k - plan.WARM
            t = tick * DT
            pose = view.get_link_transforms().numpy()[0].copy()
            vel = view.get_link_velocities().numpy()[0].copy()
            q = view.get_dof_positions().numpy()[0].copy().reshape(3, 4).T
            qd = view.get_dof_velocities().numpy()[0].copy().reshape(3, 4).T
            args = (t, 0.50, duration, 0.0, pose[0], vel[0])
            u = np.zeros((4, 3))
            kw = {}
            if plan.START <= tick < plan.END:
                u = inputs[(tick - plan.START) // plan.INTERVAL]
                if name == "single":
                    leg = (tick - plan.START) // (plan.INTERVAL * 150)
                    kw["targets"] = {LEGS[leg]: ctl.nominal(*args)[leg] + u[leg]}
                elif name not in ("legacy", "zero"):
                    kw["offsets"] = u
            ctrl = ctl.step(*args, q, qd, **kw)
            if name == "legacy":
                ctrl["nominal"] = ctrl["target"]
            assert np.max(np.abs(ctrl["target"] - ctrl["nominal"] - u)) < 1e-12
            assert np.isfinite(ctrl["tau"]).all()
            assert np.all((ctrl["ref"] > lo) & (ctrl["ref"] < hi))
            f = cv.get_normal_contact_force_matrix(DT).numpy().reshape(4, 3)[order].copy()
            fr = cv.get_friction_contact_force_matrix(DT).numpy().reshape(4, 3)[order].copy()
            for key, value in dict(
                t=t, u=u, pose=pose, vel=vel[0], q=q, qd=qd, normal=f, friction=fr, **ctrl
            ).items():
                data[key].append(value)
            if pose[0, 2] < 0.16 or np.max(np.abs(rpy(pose[0, 3:])[:2])) > 0.85:
                raise RuntimeError(f"tilt or fall: {name} {k}")
            art.set_dof_efforts(ctrl["tau"].T.flatten().astype(np.float32))
            SM.step()
        temp = path.with_suffix(".tmp")
        with temp.open("wb") as f:
            np.savez(f, seed=plan.SEEDS[name], **data)
        temp.replace(path)
        print("DONE", name, pose[0, :3], flush=True)

    for name in plan.TRIALS:
        trial(name)
    print("ALL COMPLETE", flush=True)
except BaseException:
    print(traceback.format_exc(), flush=True)
    raise
finally:
    app.close()
