"""Re-score the existing baselines and the unchanged classical controller with one judge."""

from pathlib import Path
import hashlib, itertools, sys, csv
import numpy as np

ROOT = Path(__file__).resolve().parent
OLD = ROOT.parent
V23 = OLD / "classical_walk_v23"
sys.path.insert(0, str(ROOT.parents[2] / "work" / "go2_unitree_v22"))
import score as judge

SHA = "6c1d31396c4e140420bf0cf43d407e8e741e496ccd5b96497b4ddb36e06525b2"
assert hashlib.sha256((V23 / "gait.py").read_bytes()).hexdigest() == SHA
assert (
    hashlib.sha256(Path(judge.__file__).read_bytes()).hexdigest()
    == "3954dcc653ab0e07b0dc59eeb9c6baec32ccdb541a7a8e5e2c75515bd4ffe4aa"
)
assert [x["link"].split("/")[-1] for x in judge.feet] == ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]
assert judge.geom["link_paths"][8].endswith("Head_lower")
SOURCES = {
    "classic": ROOT,
    "unitree_pd": OLD / "unitree_v22_pd",
    "unitree_pos": OLD / "unitree_v22",
    "nvidia": OLD / "step_v20",
}
ARCHIVES = {
    "unitree_pd": OLD / "unitree_v22" / "explicit.csv",
    "unitree_pos": OLD / "unitree_v22" / "trials.csv",
    "nvidia": OLD / "step_v20" / "trials.csv",
}
DISTS = (92, 96, 100, 104, 108)


def cases(dr, cm):
    return [f"{dr}_{cm:02}_50_{d:03}_+00" for d in DISTS]


def approach(row, b, stop):
    edge = 0 if row["direction"] == "up" else 6
    x = b[:, 0] - edge
    row["start_settled_cm"] = -100 * x[399]
    reached = np.flatnonzero(x[400:stop] >= -0.4)
    row["approach_mps"] = None
    if len(reached):
        i = 400 + reached[0]
        assert i - 40 >= 399
        row["approach_mps"] = float((x[i] - x[i - 40]) / 0.2)


def baseline(model):
    with ARCHIVES[model].open(encoding="utf-8-sig") as f:
        previous = {
            r["id"]: r
            for r in csv.DictReader(f)
            if float(r["v_cmd"]) == 0.5 and float(r["yaw_deg"]) == 0
        }
    assert len(previous) == dict(nvidia=90, unitree_pos=123, unitree_pd=98)[model]
    rows = []
    for key, r in previous.items():
        a = judge.score(SOURCES[model] / "raw" / (key + ".npz"))
        assert a["status"] == r["status"] and a["straight"] == int(r["straight"])
        for field in ["head_gap_mm", "y_max_cm", "tilt_max_deg", "foot_clearance_cm", "drive_s"]:
            assert abs(a[field] - float(r[field])) < 1e-5, (key, field)
        b, _, stop, _ = judge.load(SOURCES[model] / "raw" / (key + ".npz"))
        approach(a, b, stop)
        rows.append(dict(model=model, **a))
    return rows


def classical():
    rows = []
    for path in sorted((ROOT / "raw").glob("*.npz")):
        r = judge.score(path)
        with np.load(path) as f:
            r.update(reason=str(f["reason"]), clipped_pct=float(f["saturated"].mean()) * 100)
            assert str(f["sha"]) == SHA
        b, feet, stop, _ = judge.load(path)
        angle = np.degrees(np.arccos(np.clip(1 - 2 * (b[:, 3] ** 2 + b[:, 4] ** 2), -1, 1)))
        r["drive_peak_deg"] = angle[400:stop].max()
        r["after_stop_peak_deg"] = angle[stop:].max()
        r["at_stop_deg"] = angle[stop - 1]
        r["after_only_tip"] = int(r["status"] == "tip" and r["drive_peak_deg"] < 60)
        # World-edge distances, positive if the entire sphere cleared the edge.
        edge = 0 if r["direction"] == "up" else 6
        m = feet[:, :, 0] - edge - judge.radii
        for i, name in enumerate(["FL", "FR", "RL", "RR"]):
            r[name + "_margin_cm"] = m[-1, i] * 100
            r[name + "_bottom_cm"] = (feet[-1, i, 2] - judge.radii[i]) * 100
        r["both_front_only"] = int(m[-1, :2].min() > 0 and m[-1, 2:].max() <= 0)
        r["all_ever"] = int(m[400:].min(axis=1).max() > 0)
        r["front_ever"] = int(m[400:, :2].min(axis=1).max() > 0)
        approach(r, b, stop)
        rows.append(dict(model="classic", **r))
    return rows


def summarize(rows):
    groups = {}
    for row in rows:
        key = (row["model"], row["direction"], row["cm"])
        groups.setdefault(key, []).append(row)
    result = []
    for (model, dr, h), rs in sorted(groups.items()):
        result.append(
            dict(
                model=model,
                direction=dr,
                cm=h,
                n=len(rs),
                passed=sum(r["status"] == "pass" for r in rs),
                strict=sum(r["straight"] for r in rs),
                blocked=sum(r["status"] == "blocked" for r in rs),
                unstable=sum(r["status"] == "unstable" for r in rs),
                tips=sum(r["status"] == "tip" for r in rs),
                lateral=sum(r["status"] == "lateral" for r in rs),
                near=sum(r["head_gap_mm"] <= 1 for r in rs),
                max_side_cm=max(r["y_max_cm"] for r in rs),
                min_head_gap_mm=min(r["head_gap_mm"] for r in rs),
                max_tilt_deg=max(r["tilt_max_deg"] for r in rs),
                starts_cm=" ".join(str(r["start_cm"]) for r in sorted(rs, key=lambda r: r["start_cm"])),
            )
        )
    return result


def frontier(summary, model, dr, key):
    k = 0
    counts = {row["cm"]: row for row in summary if row["direction"] == dr and row["model"] == model}
    while k + 1 in counts and counts[k + 1]["n"] == 5 and counts[k + 1][key] == 5:
        k += 1
    return k


def build(partial=False):
    new = classical()
    old = list(itertools.chain.from_iterable(baseline(model) for model in ARCHIVES))
    keys = {r["id"] for r in new}
    if not partial:
        assert keys.issuperset(r["id"] for r in old)
        assert all(
            set(cases(dr, h)) <= keys for dr in ("up", "down") for h in range(int(dr == "down"), 16)
        )
    rows = new + old
    summary = summarize(rows)
    judge.write(ROOT / "trials.csv", new)
    judge.write(ROOT / "summary.csv", summary)
    prior = {m: {r["id"]: r for r in old if r["model"] == m} for m in ARCHIVES}
    comp = []
    for a in new:
        b = dict(id=a["id"], direction=a["direction"], cm=a["cm"], start_cm=a["start_cm"])
        for model in SOURCES:
            record = a if model == "classic" else prior[model].get(a["id"], {})
            for s in (
                "status",
                "straight",
                "head_gap_mm",
                "y_max_cm",
                "tilt_max_deg",
                "start_settled_cm",
                "approach_mps",
            ):
                b[model + "_" + s] = record.get(s, "")
        comp.append(b)
    judge.write(ROOT / "matched.csv", comp)
    for r in summary:
        if r["model"] == "classic":
            print(
                r["direction"],
                r["cm"],
                r["passed"],
                r["strict"],
                "/",
                r["n"],
                "tip",
                r["tips"],
                "head",
                r["near"],
                "max°",
                round(r["max_tilt_deg"], 1),
            )
    print(
        "classic",
        [
            [frontier(summary, "classic", dr, key) for key in ("passed", "strict")]
            for dr in ("up", "down")
        ],
    )
    return rows, summary


if __name__ == "__main__":
    build("--partial" in sys.argv)
