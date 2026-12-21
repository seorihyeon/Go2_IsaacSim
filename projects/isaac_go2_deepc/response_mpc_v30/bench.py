"""Rescore fresh logs with the v22 traversal judge and an independent check."""

import csv, json, sys
import numpy as np
from plan import ROOT, V28, DISTS, HEIGHTS, MODES, trial_path, START
from prepare import sha

sys.path.insert(0, str(ROOT.parents[2] / "work" / "go2_unitree_v22"))
import score

sys.path.pop(0)


def write(name, rows):
    with (ROOT / name).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)


def scenes():
    a, b = [json.loads((ROOT / (name + "_scene.json")).read_text()) for name in MODES]
    paths = {
        p.name: p
        for p in [
            ROOT.parent / "foot_id_v27" / "foot_control.py",
            ROOT.parents[2] / "work/go2_unitree_v22" / "score.py",
            *(V28 / name for name in ("model.npz", "features.py", "experiment.py", "controller.py")),
        ]
    }
    for obj in (a, b):
        for name, digest in obj.pop("hashes").items():
            assert sha(paths.get(name, ROOT / name)) == digest
    assert a == b and b["geometry"] == score.geom and b["dt"] == 0.005
    assert sha(paths["score.py"]) == "3954dcc653ab0e07b0dc59eeb9c6baec32ccdb541a7a8e5e2c75515bd4ffe4aa"
    assert b["sha"] == sha(ROOT.parent / "classical_walk_v23" / "gait.py")
    return a


def check_one(path, mode, h, d):
    r = score.score(path)
    assert (r["direction"], r["cm"], r["start_cm"], r["v_cmd"], r["yaw_deg"]) == ("up", h, d, 0.5, 0)
    b, feet, stop, head = score.load(path)
    with np.load(path) as z:
        assert str(z["mode"]) == mode
        u = z["u"]
        assert np.isfinite(z["tau"]).all() and np.isfinite(b).all()
        np.testing.assert_allclose(u, z["applied"], atol=1e-10, rtol=0)
        assert not u[:START].any() and not u[stop:].any()
        assert not u.any() if mode == "classic" or h == 0 else True
        assert len(b) == stop + 300
        assert np.max(np.abs(z["tau"])) <= 23.4001
        assert abs(z["command"][600] - 0.5) < 1.0e-8
        # Sample of interest for approach and trigger timing.
        steps = z["step_force"]
        event = np.flatnonzero(np.max(abs(steps[400:stop]), axis=(1, 2)) > 5)
        first = np.flatnonzero(np.max(abs(u), axis=1) > 1.0e-8)
        t0 = int(first[0]) if len(first) else None
        if t0 is not None:
            assert (t0 - START) % 4 == 0
        reason = str(z["reason"])
        if reason == "distance":
            assert b[stop - 1, 0] >= 0.55 and np.all(b[400 : stop - 1, 0] < 0.55)
        active = z["decisions"][:, 2].sum() if mode == "response" else 0
        r.update(
            first_command_s=None if t0 is None else (t0 - 400) * 0.005,
            first_step_load_s=None if len(event) == 0 else event[0] * 0.005,
            active_blocks=int(active),
            u_rms_mm=float(np.sqrt(np.mean(u[START:stop] ** 2))),
            u_peak_mm=np.max(abs(u)),
            limited_pct=z["saturated"][400:stop].mean() * 100,
            stop=stop,
            reason=reason,
        )
    # Use root quaternion tilt component and direct sphere bounds to cross-check classifications.
    sine = np.linalg.norm(b[:, 3:5], axis=1)
    tipped = sine[400:].max() >= 0.5
    inside = abs(feet[400:, :, 1] - h * 4).max() < 1.85
    beyond = np.min(feet[-100:, :, 0]) > 0.022
    stable = (
        sine[-100:].max() <= np.sin(np.radians(5))
        and abs(b[-100:, 2] - h * 0.01 - b[399, 2]).max() <= 0.055
        and np.linalg.norm(b[-100:, :2] - b[-1, :2], axis=1).max() <= 0.05
        and np.all((abs(feet[-100:, :, 2] - h * 0.01 - 0.022) <= 0.015).any(0))
    )
    status = (
        "tip"
        if tipped
        else "lateral"
        if not inside
        else "blocked"
        if not beyond
        else "unstable"
        if not stable
        else "pass"
    )
    assert status == r["status"]
    head_dist = np.linalg.norm(
        np.maximum(0, np.column_stack((-head[400:, 0], head[400:, 2] - h * 0.01))), axis=1
    )
    straight = (
        status == "pass"
        and abs(b[400:, 1] - 4 * h).max() <= 0.25
        and min(head_dist.min(), head[400:, 2].min()) > 0.048
    )
    assert int(straight) == r["straight"]
    r.update(
        front_beyond=bool(np.all(feet[-100:, :2, 0] > 0.022)),
        rear_beyond=bool(np.all(feet[-100:, 2:, 0] > 0.022)),
        tilt_peak_s=(np.argmax(sine[400:]) + 1) * 0.005,
        peak_before_stop_deg=np.degrees(2 * np.arcsin(min(1.0, sine[400:stop].max()))),
    )
    for i, leg in enumerate(("FL", "FR", "RL", "RR")):
        r[leg + "_margin_cm"] = 100 * (feet[-100:, i, 0].min() - 0.022)
    return dict(mode=mode, **r)


def compare(h, d, a, b, paths):
    with np.load(paths[0]) as za, np.load(paths[1]) as zb:
        end = min(a["stop"], b["stop"])
        if b["first_command_s"] is not None:
            end = min(end, 400 + round(b["first_command_s"] * 200))
        x = abs(za["links"][:end] - zb["links"][:end])
        nz = np.flatnonzero(x.max((1, 2)))
        delta = x[:, :, :3].max() * 1000
        pre = (nz[0] - 400) * 0.005 if len(nz) else None
    historical = score.score(ROOT.parent / "classical_swing_v26" / "box40" / "raw" / paths[0].name)
    return dict(
        cm=h,
        start=d,
        classic=a["status"],
        response=b["status"],
        delta=b["straight"] - a["straight"],
        tip_delta=int(b["status"] == "tip") - int(a["status"] == "tip"),
        peak_delta=b["tilt_max_deg"] - a["tilt_max_deg"],
        command_s=b["first_command_s"],
        first_pre_difference_s=pre,
        pre_max_mm=delta,
        historical=historical["status"],
        historical_straight=historical["straight"],
    )


def aggregate(rows):
    stats = []
    for mode in MODES:
        for h in sorted(HEIGHTS):
            sel = [r for r in rows if r["mode"] == mode and r["cm"] == h]
            assert sorted(r["start_cm"] for r in sel) == list(DISTS)
            angles = [r["tilt_max_deg"] for r in sel]
            stats.append(
                dict(
                    mode=mode,
                    cm=h,
                    n=len(sel),
                    straight=sum(r["straight"] for r in sel),
                    **{
                        k: sum(r["status"] == k for r in sel)
                        for k in ("pass", "tip", "blocked", "unstable", "lateral")
                    },
                    mean_peak=np.mean(angles),
                    min_peak=min(angles),
                    max_peak=max(angles),
                    active_runs=sum(r["active_blocks"] > 0 for r in sel),
                    distance_ok=" ".join(str(r["start_cm"]) for r in sel if r["straight"]),
                )
            )
    return stats


def frontier(rows):
    n = {r["cm"]: r["straight"] for r in rows if r["cm"] > 0}
    full = max((h for h, v in n.items() if v == 5), default=0)
    any_ok = max((h for h, v in n.items() if v), default=0)
    continuous = 0
    while n.get(continuous + 1) == 5:
        continuous += 1
    return dict(through=continuous, highest_all=full, highest_any=any_ok, total=sum(n.values()))


def run():
    scenes()
    rows = []
    pairs = []
    for h in sorted(HEIGHTS):
        for d in DISTS:
            paths = [trial_path(m, h, d) for m in MODES]
            ab = [check_one(p, m, h, d) for p, m in zip(paths, MODES)]
            rows.extend(ab)
            pairs.append(compare(h, d, *ab, paths))
    stats = aggregate(rows)
    write("trials.csv", rows)
    write("pairs.csv", pairs)
    write("summary.csv", stats)
    for m in MODES:
        s = [r for r in stats if r["mode"] == m]
        print(m, frontier(s), [r["straight"] for r in s], [r["tip"] for r in s])
    print(
        "Different pre-control poses",
        sum(p["pre_max_mm"] > 0 for p in pairs),
        "max mm",
        max(p["pre_max_mm"] for p in pairs),
    )


if __name__ == "__main__":
    run()
