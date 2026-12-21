"""Re-score physical measurements. No imports from landing.py."""

import sys, json, hashlib, itertools
from pathlib import Path
import numpy as np
from torque_audit import check_torque

ROOT = Path(__file__).resolve().parent
V30 = ROOT.parent / "response_mpc_v30"
V34 = ROOT.parent / "terrain_v34"
sys.path.insert(0, str(ROOT.parents[2] / "work" / "go2_unitree_v22"))
sys.path.insert(0, str(V30))
sys.path.insert(0, str(ROOT.parent / "classical_walk_v23"))
import score
import plan
import gait

HEIGHTS = range(10, 16)
SHIFTS = range(7)
REPEATS = (0, 4, 5, 6)


def path(a, h, d, run="main"):
    return ROOT / run / str(a) / plan.trial_path("response", h, d).name


def previous_path(p):
    return V34 / p.parent.parent.name / p.parent.name / p.name


def check_scene(run):
    scenes = list((ROOT / run).glob("*scene.json"))
    assert scenes
    before = json.loads(next((V34 / "main").glob("*scene.json")).read_text())
    older = before.pop("hashes")
    for scene in scenes:
        saved = json.loads(scene.read_text())
        hashes = saved.pop("hashes")
        assert before == saved
        assert set(hashes) == set(older) | {"balance.py"}
        for f, digest in hashes.items():
            if f in ("balance.py", "simulate.py"):
                assert hashlib.sha256((ROOT / f).read_bytes()).hexdigest() == digest
            else:
                assert older[f] == digest, f
        assert saved["dt"] == 0.005
    assert (
        hashes["score.py"]
        == hashlib.sha256(Path(score.__file__).read_bytes()).hexdigest()
    )
    return saved


def count_dwell(f, force, top):
    on = (
        (f[:-1, :, 0] > 0.022)
        & (abs(f[:-1, :, 2] - 0.022 - top) <= 0.015)
        & (force[1:, :, 2] >= 5.0)
    )
    dwell = np.zeros((len(f), 4), bool)
    dwell[4:] = on[3:] & on[2:-1] & on[1:-2] & on[:-3]
    return np.maximum.accumulate(dwell, axis=0)


def measured_crossing(foot, top):
    # First time the front tip of the sphere reaches x=0, before touchdown.
    x = foot[:, 0] + 0.022
    ind = np.flatnonzero((x[:-1] < 0) & (x[1:] >= 0))
    if not len(ind):
        return ""
    j = ind[0]
    alpha = -x[j] / (x[j + 1] - x[j])
    return 100 * (foot[j, 2] + alpha * (foot[j + 1, 2] - foot[j, 2]) - 0.022 - top)


MAX_RISE = 0.06


def verify_load(raw, root, stop, ev, reach):
    a = raw["load_plan"]
    n = len(a)
    leg, window, gap, dz, shift = a[:, :5].T
    nominal, chosen = a[:, 5:9], a[:, 9:13]
    expected = np.full(n, -1)
    phase = (
        (np.arange(n) - 400)[:, None] * 0.005 / 0.4 + np.array([0, 0.5, 0.5, 0])
    ) % 1.0
    for event in ev:
        k, i = map(int, event[:2])
        if (
            i >= 2
            and reach[k, :2].all()
            and not reach[k, i]
            and event[2] < 0.022
            and event[6] >= 0.022
            and event[7] > 0
        ):
            expected[k : min(stop, k + 32)] = np.where(
                phase[k : min(stop, k + 32), i] >= 0.62, i, -1
            )
    assert np.array_equal(expected, leg), np.flatnonzero(expected != leg)
    assert np.isfinite(a).all()
    mask = leg >= 0
    assert np.array_equal(chosen[~mask], nominal[~mask])
    assert not np.any(a[~mask, 1:5])
    assert np.all((chosen >= 0) & (chosen <= 125))
    t, m = np.flatnonzero(mask), leg[mask].astype(int)
    s = (phase[t, m] - 0.62) / 0.38
    f = np.clip(np.minimum(s / 0.20, (1.0 - s) / 0.30), 0.0, 1.0)
    assert np.allclose(window[t], 3 * f * f - 2 * f**3)
    assert np.all((dz >= 0) & (dz <= MAX_RISE * window + 1.0e-10))
    assert np.all(abs(shift) <= 16 * window + 1.0e-10)
    # In diagonal trot exactly half of the nominal support weight is on
    # each axle. Reconstruct the full four-vector, not just its sum.
    q = np.clip(np.minimum(phase, 0.62 - phase) / 0.06, 0.0, 1.0)
    w = 3 * q * q - 2 * q**3
    mix = w / w.sum(axis=1, keepdims=True)
    delta = mix * (700 * dz[:, None] + shift[:, None] * np.array([-2, -2, 2, 2]))
    assert np.allclose(chosen - nominal, delta, atol=1.0e-7)
    assert np.allclose(chosen.sum(axis=1) - nominal.sum(axis=1), 700 * dz, atol=1.0e-7)
    assert not np.any(chosen[t, m])
    applied = np.flatnonzero((dz > 0) | (shift != 0))
    fx = abs(raw["step_force"][400:stop, 2:, 0])
    return dict(
        eligible_ticks=len(t),
        active_ticks=len(applied),
        first_change=int(applied[0]) if len(applied) else "",
        max_dz_cm=dz.max() * 100,
        max_transfer_N=max(abs(shift)),
        rear_fx_N=fx.max(),
        mean_rise_cm=dz[mask].mean() * 100 if mask.any() else "",
        mean_shift_N=shift[mask].mean() if mask.any() else "",
        front_normal_N=raw["normal"][mask, :2, 2].sum(axis=1).mean()
        if mask.any()
        else "",
        hind_normal_N=raw["normal"][mask, 2:, 2].sum(axis=1).mean()
        if mask.any()
        else "",
    )


def analyse(p, meta, old):
    row = score.score(p)
    root, f, stop, _ = score.load(p)
    h, a, d = row["cm"], int(p.parent.name), row["start_cm"]
    top = h / 100.0
    with np.load(p) as raw:
        ev, poses, ref = raw["events"], raw["plans"], raw["pose_ref"]
        assert raw["mode"] == a and raw["sha"] == meta["sha"]
        assert np.isfinite(root).all() and np.isfinite(f).all()
        assert np.max(abs(raw["tau"])) <= 23.40001
        assert np.all(raw["ref"] >= np.array(meta["lo"]) - 1.0e-6)
        assert np.all(raw["ref"] <= np.array(meta["hi"]) + 1.0e-6)
        assert np.array_equal(raw["decisions"][:, 0], np.arange(600, stop, 4))
        assert np.all(abs(np.diff(ref, axis=0)) <= [0.0016001, 0.0022501, 0.0055001])
        assert np.all(ref[:400] == 0.0)
        assert np.array_equal(poses[:, 0].repeat(2), ev[:, 0])
        assert np.array_equal(
            poses[:, 4:8].repeat(2, axis=0)[np.arange(len(ev)), ev[:, 1].astype(int)],
            ev[:, 8],
        )
        assert np.allclose(root[399, 0], -d / 100.0, atol=0.16)
        reach = count_dwell(f, raw["step_force"], top)
        assert np.array_equal(reach, raw["reached"])
        # Invert FK and remove the recorded MPC contribution to audit the
        # 12 cm bound on the body-frame nominal swing before MPC.
        q = raw["ref"].astype(float)
        z = gait.OFFSET * np.sin(q[:, :, 0]) - np.cos(q[:, :, 0]) * (
            gait.L * np.cos(q[:, :, 1])
            + gait.LOWER * np.cos(q[:, :, 1] + q[:, :, 2] + gait.ALPHA)
        )
        z -= raw["u"][:, 2::3] * 0.001
        lift = z[~raw["limited"]].max() + 0.298
        assert lift <= 0.120001, lift
        fz_error, tau_error = check_torque(raw, root, stop, h, meta["mass"])
        new = dict(
            max_fz_error_N=fz_error,
            max_torque_error_Nm=tau_error,
            advance_cm=a,
            **verify_load(raw, root, stop, ev, reach),
            **row,
            front_seen=int(reach[stop - 1, :2].all()),
            rear_seen=int(reach[stop - 1, 2:].all()),
            reached_legs=int(reach[stop - 1].sum()),
            changed_poses=int(np.any(poses[:, 4:8] != poses[:, 8:], axis=1).sum()),
            plans=len(poses),
            swings=len(ev),
            empty=int((ev[:, 8] == 0).sum()),
            bias_swings=int((ev[:, 5] != 0).sum()),
            ik_limited=int(raw["limited"].sum()),
            max_lift_cm=lift * 100,
            saturated_pct=raw["saturated"][400:stop].mean() * 100,
            max_z_ref_cm=ref[:stop, 0].max() * 100,
        )
    if old:
        past = score.score(previous_path(p))
        new.update(v34_straight=past["straight"], v34_status=past["status"])
    swings = []
    for k, j, x0, z0, x_nom, delta, x, z, count, ap, perp, peak, needed in ev:
        k, j = int(k), int(j)
        assert k >= 400 and k < stop and abs(x) >= 0.045 - 1e-8
        assert ((k - 400) % 80) == (50 if j in (0, 3) else 10)
        assert (
            abs(x - x_nom - delta) <= 0.080001
            and abs(z - (top if x >= 0 else 0)) < 1.0e-7
        )
        assert (
            abs(x0 - f[k - 1, j, 0]) < 1.0e-6
            and abs(z0 - max(f[k - 1, j, 2] - 0.022, 0)) < 1.0e-6
        )
        # Compute (16) independently as cross products with unit chord.
        vec = np.array([x - x0, z - z0])
        samples = np.linspace([x0, z0], [x, z], 65)[1:]
        gap = np.maximum(0.0, top * (samples[:, 0] >= 0) - samples[:, 1])
        expected = gap.max() * abs(vec[0]) / max(1.0e-9, np.linalg.norm(vec))
        assert abs(perp - expected) < 1.0e-7
        assert ap == (0.5 if gap.max() <= 1.0e-6 else (gap.argmax() + 1) / 64)
        segment = f[k - 1 : k + 30, j]
        swings.append(
            dict(
                cm=h,
                advance_cm=a,
                start_cm=d,
                k=k,
                leg=gait.LEGS[j],
                lift_s=(k - 400) * 0.005,
                lift_x_cm=x0 * 100,
                lift_z_cm=z0 * 100,
                nominal_cm=x_nom * 100,
                add_cm=delta * 100,
                target_x_cm=x * 100,
                target_z_cm=z * 100,
                safe=int(count),
                apex=ap,
                normal_cm=perp * 100,
                planned_peak_cm=peak * 100,
                actual_peak_cm=segment[:, 2].max() * 100 - 2.2,
                edge_gap_cm=measured_crossing(segment, top),
                end_x_cm=segment[-1, 0] * 100,
                end_z_cm=segment[-1, 2] * 100 - 2.2,
            )
        )
    return new, swings


def summarise(rows):
    summary = []
    for h, a in sorted({(r["cm"], r["advance_cm"]) for r in rows}):
        group = [r for r in rows if r["cm"] == h and r["advance_cm"] == a]
        assert len(group) == 5
        summary.append(
            dict(
                cm=h,
                advance_cm=a,
                passed=sum(r["straight"] for r in group),
                n=len(group),
                old=sum(r["v34_straight"] for r in group)
                if "v34_straight" in group[0]
                else "",
                distances=" ".join(str(r["start_cm"]) for r in group if r["straight"]),
                front=sum(r["front_seen"] for r in group),
                rear=sum(r["rear_seen"] for r in group),
                tips=sum(r["status"] == "tip" for r in group),
                bias_trials=sum(r["bias_swings"] > 0 for r in group),
                empty_swings=sum(r["empty"] for r in group),
            )
        )
    return summary


def audit(run, heights, shifts, old=True, extra=()):
    meta = check_scene(run)
    rows, events = [], []
    pairs = list(itertools.product(heights, shifts)) + list(extra)
    for (h, a), d in itertools.product(pairs, plan.DISTS):
        r, e = analyse(path(a, h, d, run), meta, old)
        rows.append(r)
        events.extend(e)
    prefix = "" if run == "main" else run + "_"
    score.write(ROOT / ("trials.csv" if run == "main" else run + ".csv"), rows)
    score.write(ROOT / (prefix + "swings.csv"), events)
    summary = summarise(rows)
    score.write(ROOT / (prefix + "summary.csv"), summary)
    for h in heights:
        print(run, h, [(s["advance_cm"], s["passed"]) for s in summary if s["cm"] == h])
    return rows


if __name__ == "__main__":
    audit("main", HEIGHTS, SHIFTS)
    audit("repeat", (10, 11), REPEATS)
    audit(
        "boundary",
        (12, 13, 14, 15),
        (0,),
        old=True,
        extra=[(15, a) for a in range(1, 7)],
    )
    if (ROOT / "extension").exists():
        upper = sorted(
            {int(p.name.split("_")[1]) for p in (ROOT / "extension").glob("*/*.npz")}
        )
        audit("extension", upper, SHIFTS, old=True)
