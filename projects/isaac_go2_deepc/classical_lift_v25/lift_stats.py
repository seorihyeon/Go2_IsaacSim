"""Summarize placements using the unchanged reference scorer and extra foot kinematics."""

import csv
import json
import sys
from pathlib import Path
import numpy as np
from prepare import generate

ROOT = Path(__file__).resolve().parent
V24 = ROOT.parent / "classical_step_v24"
prior_path = sys.path.copy()
sys.path.insert(0, str(V24))
import evaluate as v24
from evaluate import judge

# v24 prepends a directory with standalone scripts on import. Discard that added search path.
sys.path[:] = [str(V24), *prior_path]
assert Path(v24.__file__).parent == V24

LIFTS = (41, 60, 80, 100, 120)
FOLDERS = {m: V24 if m == 41 else ROOT / f"lift_{m:03}" for m in LIFTS}
LEGS = ("FL", "FR", "RL", "RR")


def read_csv(file):
    with file.open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def diagnostics(path, row, mm, scene):
    with np.load(path) as z:
        if mm != 41:
            assert int(z["lift_mm"]) == mm
        qref = z["ref"]
        q = z["q"]
        stop = int(z["stop"])
        saturated = z["saturated"]
    row["drive_clipped_pct"] = 100 * saturated[400:stop].mean()
    row["ref_outside_deg"] = np.rad2deg(np.max(abs(qref - np.clip(qref, scene["lo"], scene["hi"]))))
    row["joint_outside_deg"] = np.rad2deg(np.max(abs(q - np.clip(q, scene["lo"], scene["hi"]))))
    root, feet, _, _ = judge.load(path)
    margin = feet[:, :, 0] - judge.radii
    row["front_end"] = int(np.sum(margin[-1, :2] > 0))
    row["rear_end"] = int(np.sum(margin[-1, 2:] > 0))
    for i, leg in enumerate(LEGS):
        # First time the whole foot has cleared the vertical edge, before the stop.
        crossed = np.flatnonzero(margin[400:stop, i] > 0)
        row[leg + "_first_s"] = (crossed[0] + 1) * 0.005 if crossed.size else None
    if row["cm"] != 0:
        return
    # Four cycles from 1.60 to 3.20 s after start on the unbroken plane.
    start, end = 720, 1040
    assert stop >= end
    bottom = (feet[start:end, :, 2] - judge.radii) * 100
    peaks = bottom.reshape(4, 80, 4).max(1)
    return dict(
        lift_mm=mm,
        start_cm=row["start_cm"],
        **{leg + "_cm": peaks[:, i].mean() for i, leg in enumerate(LEGS)},
        front_cm=peaks[:, :2].mean(),
        rear_cm=peaks[:, 2:].mean(),
        rear_min_cm=peaks[:, 2:].min(),
        rear_max_cm=peaks[:, 2:].max(),
        vx_mps=(root[end - 1, 0] - root[start - 1, 0]) / 1.6,
        clipped_pct=100 * saturated[start:end].mean(),
        tilt_deg=row["drive_peak_deg"],
    )


def build(partial=False):
    assert (ROOT / "run_lift.py").read_text(encoding="utf-8-sig") == generate()
    old = {r["id"]: r for r in read_csv(V24 / "trials.csv") if r["direction"] == "up"}
    assert set(old) == {k for h in range(16) for k in v24.cases("up", h)}
    scene = json.loads((V24 / "up_scene.json").read_text())
    rows, flat = [], []
    for mm, folder in FOLDERS.items():
        assert json.loads((folder / "up_scene.json").read_text()) == scene
        v24.ROOT = folder
        batch = [r for r in v24.classical() if r["direction"] == "up"]
        keys = {r["id"] for r in batch}
        assert keys <= old.keys() and (partial or keys == old.keys())
        for r in batch:
            if mm == 41:
                orig = old[r["id"]]
                assert r["status"] == orig["status"] and r["straight"] == int(orig["straight"])
            r.update(lift_mm=mm, model=f"L{mm}")
            s = diagnostics(folder / "raw" / (r["id"] + ".npz"), r, mm, scene)
            if s:
                flat.append(s)
            rows.append(r)
    v24.ROOT = V24
    agg = v24.summarize(rows)
    for s in agg:
        s["lift_mm"] = int(s["model"][1:])
        matches = [r for r in rows if r["model"] == s["model"] and r["cm"] == s["cm"]]
        s["passed_distances_cm"] = " ".join(str(r["start_cm"]) for r in matches if r["status"] == "pass")
        s["front_both_end"] = sum(r["front_end"] == 2 for r in matches)
        s["passed_at_distance"] = sum(
            r["status"] == "pass" and r["reason"] == "distance" for r in matches
        )
        s["rear_both_end"] = sum(r["rear_end"] == 2 for r in matches)
    agg.sort(key=lambda s: (s["lift_mm"], s["cm"]))
    if not partial:
        assert len(rows) == 400 and len(flat) == 25 and len(agg) == 80
        for name, entries in [("trials", rows), ("summary", agg), ("flat", flat)]:
            judge.write(ROOT / (name + ".csv"), entries)
    for mm in LIFTS:
        group = [a for a in agg if a["lift_mm"] == mm]
        sample = [a for a in flat if a["lift_mm"] == mm]
        print(
            mm,
            " ".join(f"{a['passed']}/{a['n']}" for a in group),
            "strict",
            "".join(str(a["strict"]) for a in group),
            "front/rear/speed/cap",
            *[
                round(float(np.mean([a[key] for a in sample])), 3)
                for key in ("front_cm", "rear_cm", "vx_mps", "clipped_pct")
            ],
            flush=True,
        )
    print("largest reference limit overrun (deg)", max(r["ref_outside_deg"] for r in rows))
    return rows, agg, flat


if __name__ == "__main__":
    build("--partial" in sys.argv)
