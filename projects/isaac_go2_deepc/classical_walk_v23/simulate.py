"""Isaac Sim 6.2 CPU PhysX. No learned policy, pose tracking trick or ROS connection."""

from pathlib import Path
import os, sys, json, traceback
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
    from gait import LEGS, DT, HEIGHT, NEUTRAL, ik, Trot, rpy

    dest = ROOT / os.getenv("WALK_OUTPUT", "raw")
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
    origin = [0.0, 0.0, HEIGHT + 0.003]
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
    (dest / "scene.json").write_text(json.dumps(meta, indent=2))
    if os.getenv("WALK_MESH"):
        from export_mesh import export

        export(stage, links, ROOT)

    def trial(speed, phase):
        print("START", speed, phase, flush=True)
        ctl = Trot(mass)
        art.set_world_poses(positions=[origin], orientations=[[1.0, 0.0, 0.0, 0.0]])
        art.set_velocities(linear_velocities=[[0.0, 0.0, 0.0]], angular_velocities=[[0.0, 0.0, 0.0]])
        art.set_dof_positions(ik(NEUTRAL).T.flatten().astype(np.float32))
        art.set_dof_velocities(np.zeros(12, np.float32))
        art.set_dof_efforts(np.zeros(12, np.float32))
        sim.update_articulations_kinematic()
        data = defaultdict(list)
        duration = 6.4
        for k in range(round((1.6 + duration + 1.6) / DT)):
            t = k * DT - 1.6
            pose = view.get_link_transforms().numpy()[0].copy()
            vel = view.get_link_velocities().numpy()[0].copy()
            q = view.get_dof_positions().numpy()[0].copy().reshape(3, 4).T
            qd = view.get_dof_velocities().numpy()[0].copy().reshape(3, 4).T
            ctrl = ctl.step(t, speed, duration, phase, pose[0], vel[0], q, qd)
            assert np.all((ctrl["ref"] > lo) & (ctrl["ref"] < hi))
            f = cv.get_normal_contact_force_matrix(DT).numpy().reshape(4, 3)[order].copy()
            fr = cv.get_friction_contact_force_matrix(DT).numpy().reshape(4, 3)[order].copy()
            for key, value in dict(
                t=t, pose=pose, vel=vel, q=q, qd=qd, normal=f, friction=fr, **ctrl
            ).items():
                data[key].append(value)
            if k % 200 == 100:
                print(
                    "STEP",
                    round(t, 2),
                    pose[0, :3].round(3),
                    np.degrees(rpy(pose[0, 3:])).round(2),
                    "F",
                    f[:, 2].round(),
                    "qd",
                    abs(qd).max().round(2),
                    flush=True,
                )
            if pose[0, 2] < 0.16 or np.max(np.abs(rpy(pose[0, 3:])[:2])) > 0.75:
                print("TILT", k, flush=True)
                break
            art.set_dof_efforts(ctrl["tau"].T.flatten().astype(np.float32))
            SM.step()
        name = "v%02d_p%03d" % (round(100 * speed), round(100 * phase))
        np.savez_compressed(dest / (name + ".npz"), speed=speed, phase=phase, duration=duration, **data)
        print("DONE", name, pose[0, :3], flush=True)

    for speed in json.loads(os.getenv("WALK_SPEEDS", "[0.3,0.5,0.15]")):
        for phase in json.loads(os.getenv("WALK_PHASES", "[0.0,0.25,0.5]")):
            trial(speed, phase)
    print("WALK COMPLETE", flush=True)
except BaseException:
    print(traceback.format_exc(), flush=True)
    raise
finally:
    app.close()
