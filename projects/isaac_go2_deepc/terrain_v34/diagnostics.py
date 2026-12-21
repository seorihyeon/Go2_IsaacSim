"""Tabulate physical outcomes, not counts of policy evaluations."""

from audit import ROOT, path, previous_path, score
import numpy as np
import csv
import hashlib


def rows(name):
    with (ROOT / name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def summary():
    main = rows("trials.csv")
    again = rows("repeat.csv") + rows("boundary.csv")
    result = []
    for h in sorted({int(r["cm"]) for r in main}):
        group = [r for r in main if int(r["cm"]) == h]
        replay = [r for r in again if int(r["cm"]) == h]

        def passes(group):
            return sum(int(r["straight"]) for r in group)

        distances = [
            passes([r for r in group if int(r["start_cm"]) == d])
            for d in (92, 96, 100, 104, 108)
        ]
        matched = [
            (r, s)
            for r in group
            for s in replay
            if r["advance_cm"] == s["advance_cm"] and r["start_cm"] == s["start_cm"]
        ]
        assert len(matched) == len(replay)
        result.append(
            dict(
                cm=h,
                v33=sum(int(r["v33_straight"]) for r in group),
                v34=passes(group),
                n=len(group),
                per_distance="/".join(map(str, distances)),
                both_front_seen=sum(int(r["front_seen"]) for r in group),
                all_four_seen=sum(int(r["reached_legs"]) == 4 for r in group),
                tips=sum(r["status"] == "tip" for r in group),
                blocked=sum(r["status"] == "blocked" for r in group),
                empty_swing_trials=sum(int(r["empty"]) > 0 for r in group),
                posed_trials=sum(int(r["changed_poses"]) > 0 for r in group),
                added_trials=sum(int(r["bias_swings"]) > 0 for r in group),
                initial_subset=passes([r for r, _ in matched]),
                repeat=passes(replay),
                repeat_n=len(replay),
                reproduce=sum(
                    int(r["straight"]) and int(s["straight"]) for r, s in matched
                ),
                flips=sum(r["straight"] != s["straight"] for r, s in matched),
            )
        )
    score.write(ROOT / "by_height.csv", result)
    for r in result:
        print(*r.values())


def compare():
    out = []
    for r in rows("trials.csv"):
        a, h, d = map(int, (r["advance_cm"], r["cm"], r["start_cm"]))
        p = path(a, h, d)
        with np.load(p) as z, np.load(previous_path(p)) as b:
            k = int(z["events"][0, 0])
            displacement = np.linalg.norm(
                z["links"][:k, 0, :3] - b["links"][:k, 0, :3], axis=1
            )
            # Compare presence of corrections and count of actual position changes.
            ev = z["events"]
            fc = (ev[:, 2] < 0) & (ev[:, 6] > 0)
            g = ev[fc]
            force = abs(z["step_force"][400 : int(z["stop"]), :, 0])
            record = dict(
                link_hash=hashlib.sha256(z["links"].tobytes()).hexdigest(),
                cm=h,
                advance_cm=a,
                start_cm=d,
                passed=r["straight"],
                front_fx_N=float(force[:, :2].max()),
                rear_fx_N=float(force[:, 2:].max()),
                any_wall=int(force.max() >= 5.0),
                pre_plan_max_mm=np.max(displacement) * 1000,
                changes=int((abs(ev[:, 6] - ev[:, 4] - ev[:, 5]) > 1.0e-6).sum()),
                upper_crossings=len(g),
                empty_crossings=int((g[:, 8] == 0).sum()),
                empty_masks=int(r["empty"]),
                ik_limited=int(r["ik_limited"]),
                total_leg_ticks=len(z["ref"]) * 4,
            )
            out.append(record)
    score.write(ROOT / "checks.csv", out)
    for h in sorted({x["cm"] for x in out}):
        group = [x for x in out if x["cm"] == h]
        passed = [x for x in out if x["cm"] == h and x["passed"] == "1"]
        print(
            h,
            "distinct trajectories (pass / total)",
            len({x["link_hash"] for x in passed}),
            len({x["link_hash"] for x in group}),
        )
        print(
            h,
            "wall Fx below 5 N in",
            sum(1 - x["any_wall"] for x in passed),
            "of",
            len(passed),
        )
    print(
        "Pre-plan base separation mm, median / maximum",
        np.median([x["pre_plan_max_mm"] for x in out]),
        max(x["pre_plan_max_mm"] for x in out),
    )
    for k in (
        "changes",
        "upper_crossings",
        "empty_crossings",
        "empty_masks",
        "ik_limited",
        "total_leg_ticks",
    ):
        print(k, sum(x[k] for x in out), sum(x[k] for x in out if x["passed"] == "1"))


if __name__ == "__main__":
    summary()
    compare()
