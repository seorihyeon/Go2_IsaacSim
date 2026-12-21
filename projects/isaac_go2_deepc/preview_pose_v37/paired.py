"""Paired comparisons. Re-score the original v36 trials and keep duplicates visible."""

import csv
from collections import Counter
import numpy as np
from verify_stairs import ROOT, HEIGHTS, DISTS, SHIFTS, path, previous, judge, key


def read(name):
    with (ROOT / name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def pair(p, other):
    with np.load(p) as now, np.load(other) as before:
        a, b = now["links"], before["links"]
        n = min(len(a), len(b))
        diff = np.any(a[:n] != b[:n], axis=(1, 2))
        same = np.array_equal(a, b)
        ref = np.any(abs(now["pose_ref"][:n] - before["pose_ref"][:n]) > 1.0e-9, axis=1)

        def first(mask):
            i = np.flatnonzero(mask)
            return float((i[0] - 400) * 0.005) if len(i) else ""

        u, v = now["plans"], before["plans"]
        m = min(len(u), len(v))
        changed = np.flatnonzero((abs(u[:m, :4] - v[:m, :4]) > 1.0e-9).any(axis=1))
        history = "same" if len(u) == len(v) else "length"
        plan_s = ""
        if len(changed):
            j = changed[0]
            k = int(min(u[j, 0], v[j, 0]))
            plan_s = (k - 400) * 0.005
            if diff[:k].any() or u[j, 0] != v[j, 0]:
                history = "prior_motion_differs"
            else:
                trace = now["preview"][j]
                history = (
                    "preview"
                    if np.allclose(trace[12:15], v[j, 1:4], atol=1.0e-9, rtol=0)
                    else "grid_or_preview"
                )
        return dict(
            same_links=int(same),
            first_plan_change_s=plan_s,
            first_plan_context=history,
            first_ref_change_s=first(ref),
            first_state_change_s=first(diff),
        )


def aggregate(main, repeats):
    trials = []
    rep = {key(r): r for r in repeats}
    assert (
        len(main)
        == len(HEIGHTS) * len(DISTS) * len(SHIFTS)
        == len({key(r) for r in main})
    )
    for row in main:
        h, a, d = key(row)
        p = path(a, h, d)
        before = previous(p)
        assert int(row["v36"]) == judge.score(before)["straight"]
        r = rep.get(key(row))
        trials.append(
            dict(
                cm=h,
                advance_cm=a,
                start_cm=d,
                v36=row["v36"],
                v37=row["straight"],
                preview_changes=row["changed"],
                first_preview_s=row["first_changed_s"],
                **pair(p, before),
                same_repeat_links=pair(p, path(a, h, d, "repeat"))["same_links"]
                if r
                else "",
                repeat=r["straight"] if r else "",
            )
        )
    judge.write(ROOT / "paired.csv", trials)
    for h in HEIGHTS:
        g = [r for r in trials if r["cm"] == h]
        print(
            h,
            "same links",
            sum(r["same_links"] for r in g),
            "ref changed",
            sum(r["first_ref_change_s"] != "" for r in g),
            "same repeat",
            sum(r["same_repeat_links"] or 0 for r in g),
        )
    results = []
    for h in [6, 7]:
        for name, selected, prefix in [
            ("v36", main, "old_"),
            ("v37", main, ""),
            ("repeat", repeats, ""),
        ]:
            g = [r for r in selected if int(r["cm"]) == h]
            if not g:
                continue

            def values(k):
                return [float(r[prefix + k]) for r in g if r[prefix + k] != ""]

            errors = values("error_up_deg")
            q = np.percentile(errors, [25, 50, 75]) if errors else [""] * 3
            contacts = Counter(values("prior_level"))
            results.append(
                dict(
                    cm=h,
                    run=name,
                    n=len(g),
                    hind_2=len(errors),
                    pitch_error_q25=q[0],
                    pitch_error_median=q[1],
                    pitch_error_q75=q[2],
                    desired_median=np.median(values("target_up_deg")) if errors else "",
                    actual_median=np.median(values("actual_up_deg")) if errors else "",
                    third_riser_hind_contact=int(sum(values("toe_contact"))),
                    last_target_2=contacts[2],
                    last_target_3=contacts[3],
                )
            )
    judge.write(ROOT / "boundary.csv", results)


if __name__ == "__main__":
    aggregate(
        read("trials.csv"), read("repeat.csv") if (ROOT / "repeat.csv").exists() else []
    )
