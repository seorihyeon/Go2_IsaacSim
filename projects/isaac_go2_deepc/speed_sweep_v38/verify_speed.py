"""Re-score the speed study directly from 200 Hz records; never run prior report scripts."""

import csv, hashlib, itertools, json, sys
from pathlib import Path
import numpy as np
from speed_torque import check_torque

ROOT = Path(__file__).resolve().parent
V37 = ROOT.parent / "preview_pose_v37"
V36 = ROOT.parent / "stairs_v36"
_original = sys.path.copy()
sys.path[:0] = [str(ROOT.parent), str(V37), str(V36)]
from preview_pose_v37 import verify_stairs as ref
from stairs_v36.audit import (
    HEIGHTS,
    DISTS,
    SHIFTS,
    EDGES,
    LEGS,
    judge,
    independent_score,
    contact_history,
    verify_gate,
)

sys.path[:] = _original
SPEEDS = (10, 20, 30, 40)


def path(v, h, a, d, run="main"):
    folder = V37 if v == 50 else ROOT
    return folder / run / str(a) / f"up_{h:02}_{v:02}_{d:03}_+00.npz"


def key(r):
    return tuple(int(r[k]) for k in ("speed_cm_s", "cm", "advance_cm", "start_cm"))


def read(name):
    with (ROOT / name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def scenes(run):
    reference = ref.scenes("main")
    files = list((ROOT / run).glob("*scene.json"))
    assert files
    for file in files:
        m = json.loads(file.read_text())
        for name, value in reference.items():
            if name != "hashes":
                assert m[name] == value, name
        assert m["hashes"].keys() == reference["hashes"].keys() | {"speed_trot.py"}
        for name, digest in reference["hashes"].items():
            if name != "simulate.py":
                assert digest == m["hashes"][name], name
        for name in ("speed_trot.py", "simulate.py"):
            assert (
                m["hashes"][name]
                == hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
            )
    return m


def monitor(raw, b, foot, stop, h, v):
    plan = raw["plans"]
    levels = raw["progress"]
    pose = raw["pose_ref"]
    force = raw["tread_force"]
    events = raw["events"]
    rec = raw["preview"]
    r = dict(
        plans=len(plan),
        both2="",
        target_up_deg="",
        actual_up_deg="",
        error_up_deg="",
        toe_contact=0,
        prior_level="",
        rear_fx_N="",
        contact_s="",
    )
    ids = np.flatnonzero((levels[:stop, 2:] >= 2).all(axis=1))
    if len(ids):
        j = ids[0]
        x, y, z, w = b[j - 1, 3:]
        real = -np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
        target = -np.degrees(pose[j, 2])
        r.update(
            both2=(j - 400) * 0.005,
            target_up_deg=target,
            actual_up_deg=real,
            error_up_deg=real - target,
        )
    # First contact of either hind paw against riser 3 before +250 ms past max X.
    ticks = np.arange(400, min(stop, 399 + np.argmax(b[399:stop, 0]) + 52))
    f = foot[ticks - 1, 2:, :]
    fx = force[ticks, 2:, 2, 0]
    collision = (
        (np.abs(f[:, :, 0] + 0.022 - 0.56) < 0.005)
        & (f[:, :, 2] - 0.022 < 3 * h * 0.01)
        & (fx < -5.0)
    )
    if collision.any():
        j, i = np.argwhere(collision)[0]
        k = ticks[j]
        last = events[(events[:, 0] <= k) & (events[:, 1] == i + 2)]
        r.update(
            toe_contact=1,
            prior_level=round(last[-1, 7] * 100 / h) if len(last) else "",
            rear_fx_N=fx[j, i],
            contact_s=(k - 400) * 0.005,
        )
    assert rec.shape == (len(plan), 26) and np.isfinite(rec).all()
    t = rec[:, 0].astype(int)
    assert np.array_equal(t, plan[:, 0]) and (np.diff(t) > 0).all()
    assert np.array_equal(rec[:, 1], b[t - 1, 0])
    assert np.allclose(rec[:, 2] - rec[:, 1], v / 500.0)
    assert np.allclose(rec[:, 3:6], pose[t - 1])
    assert np.array_equal(rec[:, 15:19], plan[:, 4:8])
    assert ((rec[:, 15:23] >= 0) & (rec[:, 15:23] <= 17)).all()
    assert ((rec[:, 24:] >= 0) & (rec[:, 24:] < 36)).all()
    assert (
        np.abs(np.diff(rec[:, 3:12].reshape(-1, 3, 3), axis=1))
        <= [0.0640001, 0.0900001, 0.2200001]
    ).all()
    staged = rec[:, 6:12].reshape(-1, 3)
    assert (
        (staged >= [0.0, -0.065, -0.14])
        & (staged <= [h * 0.05 + 0.0250001, 0.065, 0.14])
    ).all()
    applied = (rec[:, 1] <= 1.12 + 0.42) & (levels[t].min(axis=1) < 5)
    assert np.array_equal(plan[applied, 1:4], rec[applied, 6:9])
    expected = pose[t - 1] + np.clip(
        plan[:, 1:4] - pose[t - 1],
        [-0.0016, -0.00225, -0.0055],
        [0.0016, 0.00225, 0.0055],
    )
    assert np.allclose(expected, pose[t], atol=1e-10)
    influenced = (np.abs(rec[:, 6:9] - rec[:, 12:15]) > 1e-10).any(axis=1) & applied
    r.update(
        used=int(applied.sum()),
        changed=int(influenced.sum()),
        first_changed_s=(t[influenced][0] - 400) * 0.005 if influenced.any() else "",
        max_preview_dz_cm=100 * np.max(abs(rec[:, 9] - rec[:, 6]), initial=0),
    )
    return r


def check_nominal(raw, root, stop, v):
    # Integrate the original scalar trim independently before each liftoff.
    t = np.arange(stop - 400) * 0.005
    u = np.minimum(t / 0.8, 1.0)
    gain = u**2 * (3.0 - 2 * u)
    updates = 0.008 * gain * (v * 0.01 * gain - raw["vel"][400:stop, 0])
    ev = raw["events"]
    if len(ev) == 0:
        return
    trim = np.empty(len(t) + 1)
    trim[0] = 0.0
    for i, delta in enumerate(updates):
        trim[i + 1] = min(0.12, max(-0.09, trim[i] + delta))
    t = ev[:, 0].astype(int)
    x = root[t - 1, 0] + np.where(ev[:, 1] < 2, 0.1934, -0.1934)
    expected = x + 0.276 * (v / 100.0) + 0.124 * trim[t - 400]
    np.testing.assert_allclose(ev[:, 4], expected, atol=2.0e-7, rtol=0.0)


def inspect(p, m):
    r = judge.score(p)
    root, foot, stop, head = judge.load(p)
    h, a, d = r["cm"], int(p.parent.name), r["start_cm"]
    with np.load(p) as data:
        raw = {k: data[k] for k in data.files if k not in ("links",)}
    v = int(p.stem.split("_")[2])
    if v != 50:
        assert raw["velocity_cm_s"] == v
    assert r["v_cmd"] == v / 100.0 and v in SPEEDS + (50,)
    check_nominal(raw, root, stop, v)
    assert r["straight"] == independent_score(root, foot, head, h)
    np.testing.assert_allclose(raw["edges"], EDGES, atol=1e-7)
    assert raw["mode"] == a and raw["sha"] == m["sha"]
    assert np.isfinite(root).all() and np.isfinite(foot).all()
    assert np.max(abs(raw["tau"])) <= 23.40001
    assert (raw["ref"] >= np.array(m["lo"]) - 1e-6).all() and (
        raw["ref"] <= np.array(m["hi"]) + 1e-6
    ).all()
    assert np.array_equal(raw["decisions"][:, 0], np.arange(600, stop, 4))
    assert np.all(
        abs(np.diff(raw["pose_ref"], axis=0)) <= [0.0016001, 0.0022501, 0.0055001]
    )
    assert abs(root[399, 0] + d * 0.01) < 0.16
    if raw["reason"] == "distance":
        assert root[stop - 1, 0] >= 1.67 - 1.0e-7
    if raw["reason"] == "timeout":
        assert stop == 400 + round(((d + 167) / v + 3.0) / 0.005)
    F = raw["tread_force"]
    assert F.shape == (len(root), 4, 5, 3)
    assert np.allclose(F.sum(axis=2), raw["step_force"])
    history, dwell = contact_history(foot, F, h)
    assert np.array_equal(history, raw["progress"]), p
    assert np.array_equal(history == 5, raw["reached"])
    # Independently check each step-force channel against the physical bounds.
    force_mask = F[400:stop, :, :, 2] > 5.0
    if np.any(force_mask):
        dz = foot[399 : stop - 1, :, None, 2] - np.arange(1, 6) * h * 0.01
        assert np.max(dz[force_mask]) < 0.05
    verify_gate(raw["events"], history, raw["load_plan"], stop, h)
    f_err, t_err = check_torque(raw, root, stop, h, m["mass"], v)
    lift_angles = raw["ref"].astype(float)
    roll, thigh, knee = np.moveaxis(lift_angles, 2, 0)
    local_z = np.sin(roll) * [0.0955, -0.0955, 0.0955, -0.0955] - np.cos(roll) * (
        0.213 * np.cos(thigh)
        + np.hypot(0.213, 0.002) * np.cos(thigh + knee + np.arctan2(0.002, 0.213))
    )
    max_lift = (local_z - 0.001 * raw["u"][:, 2::3] + 0.298)[~raw["limited"]].max()
    assert max_lift <= 0.120001
    high = history[stop - 1]
    peak = abs(F[400:stop, :, :, 0]).max(axis=(0, 1))

    # Entry speed over the flat last 30 cm before body x=-.30 m.
    def cross(x):
        idx = np.flatnonzero(root[400:stop, 0] >= x)
        return 400 + idx[0] if len(idx) else None

    i, j = cross(-0.60), cross(-0.30)
    entry = (
        (root[j, 0] - root[i, 0]) / ((j - i) * 0.005)
        if i is not None and j is not None and i < j
        else ""
    )
    metrics = monitor(raw, root, foot, stop, h, v)
    result = dict(
        speed_cm_s=v,
        advance_cm=a,
        entry_mps=entry,
        peak_x_cm=100 * root[399:stop, 0].max(),
        approach_step_cm=v * 0.4,
        add_swings=int((raw["events"][:, 5] > 0).sum()),
        saturated_joint_ticks=int(raw["saturated"][400:stop].sum()),
        **metrics,
        **r,
        reason=str(raw["reason"]),
        front_level=high[:2].min(),
        rear_level=high[2:].min(),
        all_level=high.min(),
        upper_feet=(high == 5).sum(),
        furthest_level=high.max(),
        empty=int((raw["events"][:, 8] == 0).sum()),
        load_ticks=int((raw["load_plan"][:, 0] >= 0).sum()),
        max_impact_N=peak.max(),
        lift_cm=max_lift * 100,
        ik_limited=raw["limited"].sum(),
        f_error_N=f_err,
        tau_error_Nm=t_err,
        trajectory=hashlib.sha256(root.tobytes() + foot.tobytes()).hexdigest(),
    )
    detail = []
    for j in range(5):
        direct = dwell[:stop, :, j]

        def first(v):
            idx = np.flatnonzero(v)
            return (idx[0] - 400) * 0.005 if len(idx) else ""

        detail.append(
            dict(
                speed_cm_s=v,
                cm=h,
                advance_cm=a,
                start_cm=d,
                step=j + 1,
                all_passed=int(high.min() > j),
                front_passed=int(high[:2].min() > j),
                all_direct=int(direct.any(axis=0).all()),
                peak_fx_N=peak[j],
                **{f"{leg}_s": first(direct[:, i]) for i, leg in enumerate(LEGS)},
            )
        )
    return result, detail


def collect(run, groups):
    m = scenes("main" if run == "old" else run)
    rows = []
    steps = []
    for v, h in groups:
        for a, d in itertools.product(SHIFTS, DISTS):
            p = path(v, h, a, d, "main" if run == "old" else run)
            try:
                r, detail = inspect(p, m)
            except Exception:
                print("Failed", p, flush=True)
                raise
            assert key(r) == (v, h, a, d)
            rows.append(r)
            steps.extend(detail)
        group = rows[-35:]
        print(
            run,
            v,
            h,
            sum(r["straight"] for r in group),
            sum(r["status"] == "tip" for r in group),
            flush=True,
        )
    if rows:
        judge.write(ROOT / (run + ".csv"), rows)
        judge.write(ROOT / (run + "_steps.csv"), steps)
        print(
            run,
            "max torque and force errors",
            max(r["tau_error_Nm"] for r in rows),
            max(r["f_error_N"] for r in rows),
            flush=True,
        )
    return rows


def aggregate(new, old, repeated):
    rows = new + old
    assert len(rows) == len({key(r) for r in rows}) == 2450
    seen = {key(r): r for r in new}
    ref = {key(r)[1:]: r for r in old}
    rep = {key(r): r for r in repeated}
    assert len(repeated) == len(rep) and rep.keys() <= seen.keys()
    by_height = []
    gains = []
    paired = []
    for v, h in itertools.product(SPEEDS + (50,), HEIGHTS):
        g = [r for r in rows if key(r)[:2] == (v, h)]
        assert len(g) == 35
        wins = [r for r in g if r["straight"]]
        matched = [r for r in g if key(r) in rep]
        prior = [ref[key(r)[1:]] for r in g]
        for r, o in zip(g, prior):
            copy = rep.get(key(r))
            paired.append(
                dict(
                    speed_cm_s=v,
                    cm=h,
                    advance_cm=r["advance_cm"],
                    start_cm=r["start_cm"],
                    passed=r["straight"],
                    passed_at_50=o["straight"],
                    difference=r["straight"] - o["straight"],
                    reached=r["all_level"],
                    reached_at_50=o["all_level"],
                    repeat_pass=copy["straight"] if copy else "",
                    repeat_equal=int(copy["trajectory"] == r["trajectory"])
                    if copy
                    else "",
                )
            )
        for a in SHIFTS:
            selected = [r for r in g if r["advance_cm"] == a]
            gains.append(
                dict(
                    speed_cm_s=v,
                    cm=h,
                    advance_cm=a,
                    passed=sum(w["straight"] for w in selected),
                    passed_distances=" ".join(
                        str(w["start_cm"]) for w in selected if w["straight"]
                    ),
                )
            )

        def med(k):
            values = [r[k] for r in g if r[k] != ""]
            return np.median(values) if values else ""

        by_height.append(
            dict(
                speed_cm_s=v,
                cm=h,
                passed=len(wins),
                n=len(g),
                gained=sum(r["straight"] > o["straight"] for r, o in zip(g, prior)),
                lost=sum(r["straight"] < o["straight"] for r, o in zip(g, prior)),
                tips=sum(r["status"] == "tip" for r in g),
                blocked=sum(r["status"] == "blocked" for r in g),
                unstable=sum(r["status"] == "unstable" for r in g),
                timeouts=sum(r["reason"] == "timeout" for r in g),
                **{
                    f"reached_{j}": sum(r["all_level"] >= j for r in g)
                    for j in range(1, 6)
                },
                front_top=sum(r["front_level"] == 5 for r in g),
                entry_mps=med("entry_mps"),
                entry_n=sum(r["entry_mps"] != "" for r in g),
                median_drive_s=med("drive_s"),
                distinct=len({r["trajectory"] for r in g}),
                distinct_pass=len({r["trajectory"] for r in wins}),
                third_contact=sum(r["toe_contact"] for r in g),
                prior_2=sum(r["prior_level"] == 2 for r in g),
                pitch_error_at_2=med("error_up_deg"),
                pitch_n=sum(r["error_up_deg"] != "" for r in g),
                repeat_n=len(matched),
                repeat_pass=sum(rep[key(r)]["straight"] for r in matched),
                flips=sum(r["straight"] != rep[key(r)]["straight"] for r in matched),
                repeat_same_path=sum(
                    r["trajectory"] == rep[key(r)]["trajectory"] for r in matched
                ),
            )
        )
    judge.write(ROOT / "height.csv", by_height)
    judge.write(ROOT / "advance.csv", gains)
    judge.write(ROOT / "paired.csv", paired)
    summary = []
    for v in SPEEDS + (50,):
        g = [r for r in by_height if r["speed_cm_s"] == v]
        summary.append(
            dict(
                speed_cm_s=v,
                highest_cm=max((r["cm"] for r in g if r["passed"]), default=""),
                highest_all_cm=max(
                    (r["cm"] for r in g if r["passed"] == 35), default=""
                ),
                **{f"h{r['cm']}": r["passed"] for r in g},
                passed=sum(r["passed"] for r in g),
                gained=sum(r["gained"] for r in g),
                lost=sum(r["lost"] for r in g),
                flips=sum(r["flips"] for r in g),
            )
        )
    judge.write(ROOT / "summary.csv", summary)


if __name__ == "__main__":
    new = collect("main", itertools.product(SPEEDS, HEIGHTS))
    old = collect("old", itertools.product((50,), HEIGHTS))
    repeat_groups = sorted(
        {
            (int(p.stem.split("_")[2]), int(p.stem.split("_")[1]))
            for p in (ROOT / "repeat").glob("*/*.npz")
        }
    )
    repeated = collect("repeat", repeat_groups) if repeat_groups else []
    aggregate(new, old, repeated)
