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
V30 = ROOT.parent / "response_mpc_v30"
sys.path.insert(2, str(V30))
import plan as xp

sys.path.insert(2, str(xp.V28))
batch = os.environ["GO2_BATCH"]
shifts = tuple(int(i) for i in batch.split(","))
assert all(0 <= i <= 6 for i in shifts)
run = ROOT / os.getenv("GO2_RUN", "main")
run.mkdir(exist_ok=True)
heights = tuple(map(int, os.getenv("GO2_HEIGHTS", "10,11,12,13,14,15").split(",")))
distances = tuple(map(int, os.getenv("GO2_DISTS", "92,96,100,104,108").split(",")))


assert all(5 <= h <= 18 for h in heights)
assert len(set(heights)) == len(heights)


speeds = tuple(map(int, os.environ["GO2_SPEEDS"].split(",")))
assert (
    speeds and set(speeds) <= {10, 20, 30, 40, 50} and len(set(speeds)) == len(speeds)
)
assert len(heights) <= 5


def output(cm, h, d, speed):
    return run / str(cm) / f"up_{h:02}_{speed:02}_{d:03}_+00.npz"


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

    from measured import ResponseMPC
    from speed_trot import SpeedTrot, V36, V37
    from stairs import centres, V34, V35, DEPTH, COUNT

    sys.path.insert(0, str(V36))
    import judge

    edges = np.arange(COUNT) * DEPTH

    def shape_path(h, i):
        return f"/World/Step{h}_{i}"

    schedule = [
        (cm, h, d, speed)
        for h in heights
        for cm in shifts
        for speed in speeds
        for d in distances
    ]
    if all(output(*case).exists() for case in schedule):
        print("All raw files already present. No new simulation requested.", flush=True)
        sys.exit(0)
    su.create_new_stage()
    su.set_stage_up_axis("Z")
    su.set_stage_units(meters_per_unit=1.0)
    GroundPlane("/World/Ground")
    stage = omni.usd.get_context().get_stage()
    for h in range(5, 19):
        for i, edge_x in enumerate(edges):
            box = UsdGeom.Cube.Define(stage, shape_path(h, i))
            box.CreateSizeAttr(1.0)
            z0 = i * h * 0.01 if i else -0.50
            z1 = (i + 1) * h * 0.01
            box.AddTranslateOp().Set(
                Gf.Vec3d(float((6 + edge_x) / 2), 4.0 * h, (z0 + z1) / 2)
            )
            box.AddScaleOp().Set(Gf.Vec3f(float(6 - edge_x), 3.8, z1 - z0))
            UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    assets = get_assets_root_path() + "/Isaac"
    usd = assets + "/IsaacLab/Robots/Unitree/Go2/go2.usd"
    # Reuse only physical properties, no runner, weights or policy callback.
    env = PolicyEnvConfig.from_file(assets + "/Samples/Policies/go2/physx_env.yaml")
    path = "/World/Go2"
    spawn_policy_robot(path, usd, env.spawn, env.newton_shape_defaults)
    origin = [-1.0, 0.0, 0.5]
    art = Articulation(
        path,
        positions=origin,
        orientations=[1.0, 0.0, 0.0, 0.0],
        reset_xform_op_properties=True,
    )
    feet = [path + "/" + l + "_foot" for l in LEGS]
    for f in feet:
        PhysxSchema.PhysxContactReportAPI.Apply(
            stage.GetPrimAtPath(f)
        ).CreateThresholdAttr().Set(0.0)
    floor = [
        str(p.GetPath())
        for p in stage.Traverse()
        if str(p.GetPath()).startswith("/World/Ground")
        and p.HasAPI(UsdPhysics.CollisionAPI)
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
    assert names == [
        l + "_" + j + "_joint" for j in ("hip", "thigh", "calf") for l in LEGS
    ]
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
        filter_patterns=[
            floor + [shape_path(h, i) for h in heights for i in range(COUNT)]
            for f in feet
        ],
        max_contact_data_count=256,
    )
    order = [
        next(
            i
            for i, p in enumerate(cv.sensor_paths)
            if str(p) == f or str(p).startswith(f + "/")
        )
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

    probe_x = [float(e + dx) for e in edges for dx in (-0.01, 0.01)] + [5.99, 6.01]
    probes = {str(h): [height(x, 4.0 * h) for x in probe_x] for h in range(5, 19)}
    for h, z in probes.items():
        expected = [int(h) * 0.01 * j for i in range(COUNT) for j in (i, i + 1)] + [
            int(h) * 0.01 * COUNT,
            0.0,
        ]
        assert np.allclose(z, expected, atol=0.0001), (h, z)
    meta.update(
        sha=sha, geometry=geo, surface_m=probes, probe_x=probe_x, edges=edges.tolist()
    )
    meta["hashes"] = {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in (
            Path(__file__),
            V30 / "plan.py",
            V34 / "landing.py",
            V35 / "balance.py",
            V36 / "stairs.py",
            V37 / "preview.py",
            ROOT / "speed_trot.py",
            V36 / "judge.py",
            from_path / "foot_control.py",
            Path(reference.__file__),
        )
    }
    for p in (
        V30 / "measured.py",
        V30 / "kernel.py",
        V30 / "responses.npz",
        xp.V28 / "model.npz",
        xp.V28 / "controller.py",
        xp.V28 / "features.py",
        xp.V28 / "experiment.py",
    ):
        meta["hashes"][p.name] = hashlib.sha256(p.read_bytes()).hexdigest()
    previous = json.loads((V30 / "response_scene.json").read_text())
    assert all(
        meta[k] == previous[k]
        for k in ("dt", "mass", "links", "feet", "names", "lo", "hi", "sha")
    )
    assert all(
        meta["hashes"][k] == v
        for k, v in previous["hashes"].items()
        if k != "simulate.py"
    )
    original37 = json.loads(next((V37 / "main").glob("*scene.json")).read_text())
    assert all(
        meta["hashes"][key] == val
        for key, val in original37["hashes"].items()
        if key != "simulate.py"
    )
    scene = run / (
        "batch_"
        + "-".join(map(str, speeds))
        + "_"
        + batch
        + "_"
        + "-".join(map(str, heights))
        + "_scene.json"
    )
    if scene.exists():
        original = json.loads(scene.read_text())
        if original != json.loads(json.dumps(meta)):
            raise RuntimeError(
                "Scene or implementation changed. Use a fresh run folder instead of mixing runs."
            )
    else:
        scene.write_text(json.dumps(meta, indent=2))

    def trial(mode, h, d, speed):
        assert h in heights
        first = 1 + COUNT * heights.index(h)
        direction = "up"
        file = output(mode, h, d, speed)
        file.parent.mkdir(parents=True, exist_ok=True)
        if file.exists():
            return
        begin = time.monotonic()
        edge = 0 if direction == "up" else 6
        level = h * 0.01 if edge else 0.0
        center = h * 4.0
        origin = [edge - d * 0.01, center, level + 0.50]
        ctl = SpeedTrot(mass, lo, hi, h, mode, speed)
        mpc = ResponseMPC()
        action = np.zeros(12)
        loads = np.zeros((4, 3))
        nload = 0
        decisions = []
        art.set_world_poses(positions=[origin], orientations=[[1.0, 0.0, 0.0, 0.0]])
        art.set_velocities(
            linear_velocities=[[0.0, 0.0, 0.0]], angular_velocities=[[0.0, 0.0, 0.0]]
        )
        art.set_dof_positions(ik(NEUTRAL).T.flatten().astype(np.float32))
        art.set_dof_velocities(np.zeros(12, np.float32))
        art.set_dof_velocity_targets(np.zeros(12, np.float32))
        art.set_dof_efforts(np.zeros(12, np.float32))
        sim.update_articulations_kinematic()
        samples = defaultdict(list)
        drive_steps = round(((d + 55 + 100 * edges[-1]) / speed + 3.0) / DT)
        stop = None
        reason = "timeout"
        pose = view.get_link_transforms().numpy()[0].copy()
        assert np.allclose(pose[0, :3], origin, atol=1e-5)
        for k in range(400 + drive_steps + 300):
            # Same fixed coordinates as v30 for the low-level controller.
            base = pose[0].copy()
            base[1] -= center
            base[2] -= level
            vel = view.get_link_velocities().numpy()[0, 0].copy()
            q = view.get_dof_positions().numpy()[0].reshape(3, 4).T.copy()
            qd = view.get_dof_velocities().numpy()[0].reshape(3, 4).T.copy()
            t = (k - 400) * DT
            # The planner sees the edge. Speed control and the MPC are still terrain-blind.
            duration = (stop - 400) * DT if stop is not None else drive_steps * DT + 1.0
            forces = (
                cv.get_normal_contact_force_matrix(DT)
                .numpy()
                .reshape(4, len(heights) * COUNT + 1, 3)[order]
                .copy()
            )
            normal = forces.sum(axis=1)
            samples["normal"].append(normal)
            flight_force = forces[:, first : first + COUNT].copy()
            samples["tread_force"].append(flight_force)
            samples["step_force"].append(flight_force.sum(axis=1))
            loads += normal
            nload += 1
            if k % xp.DTICKS == 0:
                if stop is None and k >= xp.START:
                    j = (k - xp.START) // xp.DTICKS
                    assert nload == 4
                    tic = time.perf_counter()
                    action = mpc.step(j, base[3:], vel, q, loads / nload)
                    decisions.append([k, *mpc.info, (time.perf_counter() - tic) * 1000])
                loads.fill(0.0)
                nload = 0
            if stop is not None:
                action = np.zeros(12)
            ctrl, limited = ctl.control(
                k,
                t,
                duration,
                base,
                vel,
                q,
                qd,
                centres(pose[ids]),
                flight_force[:, :, 2],
                stop is not None,
                action,
            )
            samples["load_plan"].append(ctl.trace.copy())
            samples["limited"].append(limited)
            samples["pose_ref"].append(ctl.pose.copy())
            samples["reached"].append(ctl.reached.copy())
            samples["progress"].append(ctl.passed.sum(axis=1))
            samples["u"].append(action.copy())
            samples["applied"].append((ctrl["target"] - ctrl["nominal"]).ravel() * 1000)
            assert np.isfinite(ctrl["tau"]).all()
            art.set_dof_efforts(ctrl["tau"].T.flatten().astype(np.float32))
            SM.step()
            pose = view.get_link_transforms().numpy()[0].copy()
            root = pose[0]
            samples["links"].append(pose)
            samples["command"].append(ctrl["command"])
            samples["saturated"].append(ctrl["saturated"])
            samples["tau"].append(ctrl["tau"].astype(np.float32))
            samples["q"].append(q)
            samples["qd"].append(qd)
            samples["ref"].append(ctrl["ref"].astype(np.float32))
            samples["vel"].append(vel)
            if k == 399:
                assert (
                    0.15 < root[2] - level < 0.4
                    and abs(root[0] - origin[0]) < 0.16
                    and abs(root[1] - center) < 0.10
                ), root
            if k >= 400 and stop is None:
                if root[0] - edges[-1] >= 0.55:
                    reason = "distance"
                elif root[3] ** 2 + root[4] ** 2 > 0.5:
                    reason = "tilt"
                elif abs(root[1] - center) > 1.4:
                    reason = "side"
                elif k + 1 < 400 + drive_steps:
                    continue
                stop = k + 1
            if stop is not None and k + 1 == stop + 300:
                break
        assert len(samples["links"]) == stop + 300
        if h and reason == "distance":
            assert np.max(np.asarray(samples["step_force"])[400:stop, :, 2]) > 5
        with file.with_suffix(".tmp").open("wb") as stream:
            np.savez(
                stream,
                stop=stop,
                edges=edges,
                reason=reason,
                sha=sha,
                mode=mode,
                velocity_cm_s=speed,
                decisions=decisions,
                preview=np.asarray(ctl.preview, dtype=float).reshape(-1, 26),
                plans=np.asarray(ctl.plans, dtype=float).reshape(-1, 12),
                events=np.asarray(ctl.events, dtype=float).reshape(-1, 13),
                **samples,
            )
        file.with_suffix(".tmp").rename(file)
        r = judge.score(file)
        print(
            "DONE",
            mode,
            file.stem,
            r["status"],
            r["straight"],
            reason,
            "tilt",
            round(r["tilt_max_deg"], 1),
            "x",
            round(r["body_x_cm"], 1),
            "s",
            round(time.monotonic() - begin, 2),
            flush=True,
        )

    for case in schedule:
        trial(*case)
    print("FINISHED", batch, flush=True)
except Exception:
    print(traceback.format_exc(), flush=True)
    raise
finally:
    app.close()
