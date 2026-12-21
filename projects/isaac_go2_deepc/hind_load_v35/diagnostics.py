"""Match outcomes and compare equal-time physical measurements around first intervention."""

from audit import ROOT, score, plan, path, previous_path
import hashlib, csv
import numpy as np


def read(name):
    with (ROOT / name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def key(r):
    return tuple(int(r[x]) for x in ("advance_cm", "cm", "start_cm"))


def signature(z):
    return hashlib.sha256(z["links"].tobytes()).hexdigest()


def pair(r, run):
    a, h, d = key(r)
    p = path(a, h, d, run)
    v = previous_path(p)
    with np.load(p) as f, np.load(v) as g:
        active = r["first_change"] != ""
        summary = dict(
            cm=h,
            advance_cm=a,
            start_cm=d,
            old=int(r["v34_straight"]),
            new=int(r["straight"]),
            active=int(active),
            trajectory=signature(f),
            old_trajectory=signature(g),
            old_peak_N=abs(g["step_force"][400 : int(g["stop"]), 2:, 0]).max(),
            peak_N=float(r["rear_fx_N"]),
        )
        if not active:
            return summary, None
        start = int(r["first_change"])
        leg = int(f["load_plan"][start, 0])
        k = int(max(e[0] for e in f["events"] if e[0] <= start and e[1] == leg))
        # Require the same physical history and input up to the first nonzero correction.
        exact = (
            np.array_equal(g["links"][:start], f["links"][:start])
            and np.array_equal(g["tau"][:start], f["tau"][:start])
            and all(
                np.array_equal(g[x][: start + 1], f[x][: start + 1])
                for x in ("q", "qd", "vel", "ref", "u", "applied", "pose_ref")
            )
        )
        old_b, old_f, _, _ = score.load(v)
        b, foot, _, _ = score.load(p)
        j = slice(k, k + 30)
        pos = slice(k - 1, k + 30)
        if len(old_b) < k + 30:
            assert not exact
            return summary, None
        sample = f["load_plan"][j]
        F = g["normal"][j, :, 2]
        G = f["normal"][j, :, 2]
        gap = (b[pos, 2] - old_b[pos, 2]) * 1000
        z0 = old_f[pos, leg, 2]
        z1 = foot[pos, leg, 2]
        record = dict(
            cm=h,
            advance_cm=a,
            start_cm=d,
            tick=k,
            first_tick=start,
            leg=("RL", "RR")[leg - 2],
            exact=int(exact),
            old=summary["old"],
            new=summary["new"],
            dz_ref_mm=sample[:, 3].mean() * 1000,
            transfer_N=sample[:, 4].mean(),
            extra_spring_N=700 * sample[:, 3].mean(),
            body_z_at_100ms_mm=gap[20],
            body_z_at_end_mm=gap[-1],
            peak_toe_diff_mm=(z1.max() - z0.max()) * 1000,
            old_peak_toe_cm=z0.max() * 100 - 2.2,
            new_peak_toe_cm=z1.max() * 100 - 2.2,
            front_normal_diff_N=(G[:, :2] - F[:, :2]).sum(axis=1).mean(),
            hind_normal_diff_N=(G[:, 2:] - F[:, 2:]).sum(axis=1).mean(),
            old_fx_N=abs(g["step_force"][j, leg, 0]).max(),
            new_fx_N=abs(f["step_force"][j, leg, 0]).max(),
        )
        return summary, record


def main():
    trials = read("trials.csv") + read("extension.csv")
    repeats = read("repeat.csv") + read("boundary.csv")
    if (ROOT / "upper_repeat.csv").exists():
        repeats += read("upper_repeat.csv")
    lookup = {key(r): r for r in repeats}
    assert len(lookup) == len(repeats)
    pairs, matched, heights = [], [], []
    for r in trials:
        a, h, d = key(r)
        summary, p = pair(r, "main" if h <= 15 else "extension")
        pairs.append(summary)
        if p:
            matched.append(p)
    score.write(ROOT / "pairs.csv", pairs)
    score.write(ROOT / "first_swing.csv", matched)

    def med(arr):
        return float(np.median(arr)) if len(arr) else ""

    for h in sorted({r["cm"] for r in pairs}):
        group = [r for r in pairs if r["cm"] == h]
        assert len(group) == 35
        same = [r for r in matched if r["cm"] == h and r["exact"]]
        all_r = [r for r in trials if key(r)[1] == h]
        again = [r for r in all_r if key(r) in lookup]
        by_dist = " / ".join(
            str(sum(r["new"] for r in group if r["start_cm"] == d)) for d in plan.DISTS
        )
        one = dict(
            cm=h,
            v34=sum(r["old"] for r in group),
            v35=sum(r["new"] for r in group),
            improved=sum(r["new"] > r["old"] for r in group),
            regressed=sum(r["new"] < r["old"] for r in group),
            n=len(group),
            by_distance=by_dist,
            tips=sum(r["status"] == "tip" for r in all_r),
            active=sum(r["active"] for r in group),
            exact_first=len(same),
            distinct_pass=len({r["trajectory"] for r in group if r["new"]}),
            distinct=len({r["trajectory"] for r in group}),
            both_front=sum(int(r["front_seen"]) for r in all_r),
            all_four=sum(int(r["reached_legs"]) == 4 for r in all_r),
            matched_body_mm=med([r["body_z_at_100ms_mm"] for r in same]),
            matched_peak_mm=med([r["peak_toe_diff_mm"] for r in same]),
            initial_subset=sum(int(r["straight"]) for r in again),
            repeat_pass=sum(int(lookup[key(r)]["straight"]) for r in again),
            repeat_n=len(again),
            flips=sum(r["straight"] != lookup[key(r)]["straight"] for r in again),
        )
        heights.append(one)
        print(h, one["v34"], one["v35"], by_dist, one["repeat_pass"], one["repeat_n"])
    score.write(ROOT / "by_height.csv", heights)
    exact = [r for r in matched if r["exact"]]
    for field in (
        "dz_ref_mm",
        "transfer_N",
        "body_z_at_100ms_mm",
        "peak_toe_diff_mm",
        "front_normal_diff_N",
        "hind_normal_diff_N",
        "old_fx_N",
        "new_fx_N",
    ):
        data = [v[field] for v in exact]
        print(field, len(data), np.round(np.percentile(data, [25, 50, 75]), 2))
    print(
        "max errors",
        max(float(r["max_fz_error_N"]) for r in trials + repeats),
        max(float(r["max_torque_error_Nm"]) for r in trials + repeats),
    )


if __name__ == "__main__":
    main()
