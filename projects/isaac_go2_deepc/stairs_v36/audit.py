"""Offline validation and aggregation for the 5 x 28 cm ascent."""

from pathlib import Path
import hashlib
import itertools
import json
import sys
import numpy as np

_original_path = sys.path.copy()
import judge

ROOT = Path(__file__).resolve().parent
V35 = ROOT.parent / "hind_load_v35"
sys.path.insert(0, str(V35))
from torque_audit import check_torque

sys.path[:] = _original_path

HEIGHTS = tuple(range(5, 19))
DISTS = (92, 96, 100, 104, 108)
SHIFTS = tuple(range(7))
EDGES = np.array([0.0, 0.28, 0.56, 0.84, 1.12])
LEGS = ("FL", "FR", "RL", "RR")


def path(a, h, d, run="main"):
    return ROOT / run / str(a) / f"up_{h:02}_50_{d:03}_+00.npz"


def scenes(run):
    reference = json.loads(next((V35 / "main").glob("*scene.json")).read_text())
    files = list((ROOT / run).glob("*scene.json"))
    assert files
    for p in files:
        m = json.loads(p.read_text())
        for name, v in reference.items():
            if name not in ("surface_m", "hashes"):
                assert m[name] == v, name
        for name, digest in reference["hashes"].items():
            if name != "simulate.py":
                assert digest == m["hashes"][name], name
        for name in ("stairs.py", "judge.py", "simulate.py"):
            assert (
                m["hashes"][name]
                == hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
            )
        np.testing.assert_allclose(m["edges"], EDGES)
        assert len(m["surface_m"]) == 14
        for h in HEIGHTS:
            expected = np.array([0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 0]) * h * 0.01
            np.testing.assert_allclose(m["surface_m"][str(h)], expected, atol=0.0001)
    return m


def contact_history(f, F, h):
    # f is post-integration, forces are pre-integration. Use only sustained
    # contact with the correct top, never a lateral collision with a riser.
    valid = np.zeros_like(F[:, :, :, 2], dtype=bool)
    valid[1:] = (
        (F[1:, :, :, 2] >= 5.0)
        & (f[:-1, :, None, 0] > EDGES + 0.022)
        & (np.abs(f[:-1, :, None, 2] - 0.022 - h * np.arange(1, 6) / 100.0) <= 0.015)
    )
    valid[:400] = False
    dwell = np.zeros_like(valid)
    dwell[3:] = valid[3:] & valid[2:-1] & valid[1:-2] & valid[:-3]
    history = np.maximum.accumulate(np.max(dwell * np.arange(1, 6), axis=2), axis=0)
    return history, dwell


def verify_gate(events, progress, load, stop, h):
    active = np.full(len(load), -1)
    for e in events:
        k, leg = int(e[0]), int(e[1])
        level = int(np.count_nonzero(EDGES <= e[6]))
        assert abs(e[7] - h * level / 100.0) < 1e-6
        assert np.min(abs(EDGES - e[6])) >= 0.045 - 1e-7
        assert abs(e[6] - e[4] - e[5]) <= 0.080001
        if (
            leg >= 2
            and level
            and np.min(progress[k, :2]) >= level > progress[k, leg]
            and e[2] < EDGES[level - 1] + 0.022
        ):
            for j in range(k, min(k + 32, stop)):
                phase = ((0.5 if leg == 2 else 0.0) + (j - 400) * 0.005 / 0.4) % 1.0
                if phase < 0.62:
                    break
                active[j] = leg
    assert np.array_equal(active, load[:, 0])
    assert np.all(load[active < 0, 3:5] == 0.0)
    assert np.all(load[:, 3] >= 0) and np.max(load[:, 3]) <= 0.060001
    assert np.max(abs(load[:, 4])) <= 16.0001
    assert np.allclose(
        load[:, 9:].sum(axis=1) - load[:, 5:9].sum(axis=1), 700 * load[:, 3]
    )
    assert np.all((load[:, 9:] >= 0) & (load[:, 9:] <= 125))


def independent_score(root, foot, head, h):
    # Final 100 ticks, measured head-to-solid distance at all five corners.
    final = foot[-100:]
    line = np.max(abs(root[400:, 1] - 4 * h)) <= 0.25
    up = 1.0 - 2.0 * (root[:, 3] ** 2 + root[:, 4] ** 2)
    ok = (
        up[400:].min() > 0.5
        and up[-100:].min() >= np.cos(np.deg2rad(10.0))
        and (final[:, :, 0] > 1.142).all()
        and (np.abs(final[:, :, 2] - 0.022 - h * 0.05) <= 0.015).any(axis=0).all()
        and np.abs(root[-100:, 2] - h * 0.05 - root[399, 2]).max() <= 0.055
        and np.hypot(*(root[-100:, :2] - root[-1, :2]).T).max() <= 0.05
    )
    clear = (head[400:, 2] > 0.048).all()
    for j, x in enumerate(EDGES, 1):
        dx = np.clip(x - head[400:, 0], 0, None)
        dz = np.clip(head[400:, 2] - h * j / 100.0, 0, None)
        clear &= (dx * dx + dz * dz > 0.048**2).all()
    return int(line and ok and clear)


def inspect(p, m):
    r = judge.score(p)
    root, foot, stop, head = judge.load(p)
    h, a, d = r["cm"], int(p.parent.name), r["start_cm"]
    with np.load(p) as data:
        raw = {k: data[k] for k in data.files if k not in ("links",)}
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
        assert stop == 400 + round(((d + 167) / 50.0 + 3.0) / 0.005)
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
    f_err, t_err = check_torque(raw, root, stop, h, m["mass"])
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
    result = dict(
        advance_cm=a,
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


def key(r):
    return tuple(int(r[k]) for k in ("cm", "advance_cm", "start_cm"))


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
