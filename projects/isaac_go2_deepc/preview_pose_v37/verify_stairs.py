"""Compare matched v37 and v36 trials on the same staircase."""

import hashlib, itertools, json, sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
V36 = ROOT.parent / "stairs_v36"
_original_path = sys.path.copy()
sys.path[:0] = [str(ROOT.parent), str(V36)]
from stairs_v36 import audit as old
from stairs_v36.audit import HEIGHTS, SHIFTS, DISTS, judge, key

sys.path[:] = _original_path


def path(a, h, d, run="main"):
    return ROOT / run / str(a) / f"up_{h:02}_50_{d:03}_+00.npz"


def previous(p):
    return V36 / "main" / p.parent.name / p.name


def scenes(run):
    reference = old.scenes("main")
    files = list((ROOT / run).glob("*scene.json"))
    assert files
    for file in files:
        m = json.loads(file.read_text())
        for name, value in reference.items():
            if name != "hashes":
                assert m[name] == value, name
        assert m["hashes"].keys() == reference["hashes"].keys() | {"preview.py"}
        for name, digest in reference["hashes"].items():
            if name != "simulate.py":
                assert digest == m["hashes"][name], name
        for name in ("preview.py", "simulate.py"):
            assert (
                m["hashes"][name]
                == hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
            )
    return m


def monitor(p):
    # Support first recorded at tick k is computed from post-integration
    # links k-1 and the normal forces at k, as in the actual controller.
    with np.load(p) as z:
        b = z["links"][:, 0].astype(float)
        plan = z["plans"]
        stop = int(z["stop"])
        levels = z["progress"]
        pose = z["pose_ref"]
        force = z["tread_force"]
        events = z["events"]
        rec = z["preview"] if "preview" in z else None
    h = int(p.stem.split("_")[1])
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
    _, foot, _, _ = judge.load(p)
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
    if rec is None:
        return r
    assert rec.shape == (len(plan), 26) and np.isfinite(rec).all()
    t = rec[:, 0].astype(int)
    assert np.array_equal(t, plan[:, 0]) and (np.diff(t) > 0).all()
    assert np.array_equal(rec[:, 1], b[t - 1, 0])
    assert np.allclose(rec[:, 2] - rec[:, 1], 0.1)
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


def inspect(p, m):
    r, steps = old.inspect(p, m)
    other = previous(p)
    before = judge.score(other)
    b = monitor(other)
    now = monitor(p)
    r.update(now)
    r.update(
        v36=before["straight"],
        baseline_status=before["status"],
        diff=r["straight"] - before["straight"],
        **{"old_" + name: val for name, val in b.items()},
    )
    return r, steps


def run_audit(run, heights, shifts=SHIFTS):
    m = scenes(run)
    rows, steps = [], []
    for h, a, d in itertools.product(heights, shifts, DISTS):
        p = path(a, h, d, run)
        try:
            r, s = inspect(p, m)
        except Exception:
            print("Failed", p, flush=True)
            raise
        rows.append(r)
        steps.extend(s)
    prefix = "" if run == "main" else run + "_"
    judge.write(ROOT / ("trials.csv" if run == "main" else run + ".csv"), rows)
    judge.write(ROOT / (prefix + "steps.csv"), steps)
    groups = []
    for h in heights:
        for a in shifts:
            g = [r for r in rows if r["cm"] == h and r["advance_cm"] == a]
            groups.append(
                dict(
                    cm=h,
                    advance_cm=a,
                    n=len(g),
                    passed=sum(r["straight"] for r in g),
                    passed_distances=" ".join(
                        str(r["start_cm"]) for r in g if r["straight"]
                    ),
                )
            )
        print(run, h, [r["passed"] for r in groups if r["cm"] == h], flush=True)
    judge.write(ROOT / (prefix + "summary.csv"), groups)
    return rows


def summarize(rows, repeats):
    rep = {key(r): r for r in repeats}
    result = []
    for h in HEIGHTS:
        g = [r for r in rows if r["cm"] == h]
        wins = [r for r in g if r["straight"]]
        matched = [r for r in g if key(r) in rep]
        result.append(
            dict(
                cm=h,
                n=len(g),
                passed=len(wins),
                old=sum(r["v36"] for r in g),
                gained=sum(r["diff"] == 1 for r in g),
                lost=sum(r["diff"] == -1 for r in g),
                affected=sum(r["changed"] > 0 for r in g),
                changed=sum(r["changed"] for r in g),
                used=sum(r["used"] for r in g),
                by_distance="/".join(
                    str(sum(r["straight"] for r in g if r["start_cm"] == d))
                    for d in DISTS
                ),
                tips=sum(r["status"] == "tip" for r in g),
                blocked=sum(r["status"] == "blocked" for r in g),
                unstable=sum(r["status"] == "unstable" for r in g),
                front_top=sum(r["front_level"] == 5 for r in g),
                **{
                    "all_reached_" + str(step): sum(r["all_level"] >= step for r in g)
                    for step in range(1, 6)
                },
                distinct=len({r["trajectory"] for r in g}),
                distinct_pass=len({r["trajectory"] for r in wins}),
                repeat_n=len(matched),
                repeat_pass=sum(rep[key(r)]["straight"] for r in matched),
                initial_subset=sum(r["straight"] for r in matched),
                flips=sum(r["straight"] != rep[key(r)]["straight"] for r in matched),
            )
        )
    judge.write(ROOT / "by_height.csv", result)
    print(
        "max errors",
        max(r["tau_error_Nm"] for r in rows + repeats),
        max(r["f_error_N"] for r in rows + repeats),
    )


if __name__ == "__main__":
    rows = run_audit("main", HEIGHTS)
    repeats = []
    if (ROOT / "repeat").exists():
        selected = sorted(
            {int(p.name.split("_")[1]) for p in (ROOT / "repeat").glob("*/*.npz")}
        )
        repeats = run_audit("repeat", selected)
    summarize(rows, repeats)
