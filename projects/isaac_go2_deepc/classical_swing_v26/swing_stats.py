"""Rescore the 12 cm baseline and the swing-only variants in isolated directories."""

import sys, json, hashlib
from pathlib import Path
import numpy as np
from prepare_swing import ROOT, runner

V25 = ROOT.parent / "classical_lift_v25"
V24 = ROOT.parent / "classical_step_v24"
V23 = ROOT.parent / "classical_walk_v23"
sys.path[:0] = [str(V25), str(V23)]
from lift_stats import read_csv, diagnostics, v24, judge
from swing import PROFILES

assert Path(v24.__file__).parent == V24
assert Path(diagnostics.__code__.co_filename).parent == V25
FOLDERS = {name: V25 / "lift_120" if name == "sine" else ROOT / name for name in PROFILES}
LABELS = dict(sine="기존 곡선", hold20="20% 유지", hold40="40% 유지", box40="40% 유지 + 전진 집중")
SHA = hashlib.sha256((ROOT / "swing.py").read_bytes()).hexdigest()


def extra(path, row, name, scene):
    sample = diagnostics(path, row, 120, scene)
    with np.load(path) as z:
        assert int(z["lift_mm"]) == 120
        if name != "sine":
            assert str(z["profile"]) == name and str(z["swing_sha"]) == SHA
        if not sample:
            return
        # Same 4-cycle segment as flat.csv in v25.
        ref = z["ref"][719:1040].astype(float)
        rates = np.diff(ref, axis=0) * 200
        sample.update(
            model=name,
            ref_peak_rad_s=abs(rates).max(),
            qd_peak_rad_s=abs(z["qd"][720:1040]).max(),
            ref_fast_pct=(abs(rates) > 30).mean() * 100,
        )
    body, f, _, _ = judge.load(path)
    x, y, z, w = body[720:1040, 3:].T
    sample["nose_up_deg"] = -np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))).mean()
    feet = (f[720:1040, :, 2] - judge.radii) * 100
    for key, sl in [("front", slice(0, 2)), ("rear", slice(2, 4))]:
        sample[key + "_above_10cm_ms"] = (feet[:, sl] >= 10).mean() * 400
    return sample


def build(partial=False):
    assert (ROOT / "run_swing.py").read_text(encoding="utf-8-sig") == runner()
    original = {r["id"]: r for r in read_csv(V25 / "trials.csv") if r["lift_mm"] == "120"}
    assert set(original) == {k for h in range(16) for k in v24.cases("up", h)}
    scene = json.loads((V24 / "up_scene.json").read_text())
    rows, flat = [], []
    for name, folder in FOLDERS.items():
        assert json.loads((folder / "up_scene.json").read_text()) == scene
        try:
            v24.ROOT = folder
            batch = v24.classical()
        finally:
            v24.ROOT = V24
        keys = {r["id"] for r in batch}
        assert keys <= original.keys() and (partial or keys == original.keys())
        for r in batch:
            if name == "sine":
                stored = original[r["id"]]
                assert r["status"] == stored["status"] and int(stored["straight"]) == r["straight"]
                for field in ["drive_s", "head_gap_mm", "y_max_cm", "tilt_max_deg"]:
                    assert abs(float(stored[field]) - r[field]) < 1e-5
            r.update(model=name, lift_mm=120)
            s = extra(folder / "raw" / (r["id"] + ".npz"), r, name, scene)
            if s:
                flat.append(s)
            rows.append(r)
    agg = v24.summarize(rows)
    agg.sort(key=lambda a: (PROFILES.index(a["model"]), a["cm"]))
    for s in agg:
        rs = [r for r in rows if (r["model"], r["cm"]) == (s["model"], s["cm"])]
        s["passed_starts"] = " ".join(str(r["start_cm"]) for r in rs if r["status"] == "pass")
        s["strict_starts"] = " ".join(str(r["start_cm"]) for r in rs if r["straight"])
        s["distance_pass"] = sum(r["status"] == "pass" and r["reason"] == "distance" for r in rs)
        s["blocked_rear_only"] = sum(
            r["status"] == "blocked" and r["front_end"] == 2 and r["rear_end"] < 2 for r in rs
        )
    for m in PROFILES:
        g = [s for s in agg if s["model"] == m]
        group = [a for a in flat if a["model"] == m]
        print(
            m,
            " ".join(f"{a['passed']}/{a['n']}" for a in g),
            "strict",
            "".join(str(a["strict"]) for a in g),
        )
        print(
            "front/rear/rear_ms/v/cap%/refMax/qMax",
            *[
                round(float(np.mean([a[k] for a in group])), 3)
                for k in [
                    "front_cm",
                    "rear_cm",
                    "rear_above_10cm_ms",
                    "vx_mps",
                    "clipped_pct",
                    "ref_peak_rad_s",
                    "qd_peak_rad_s",
                ]
            ],
        )
    print("ref_limit_deg", max(r["ref_outside_deg"] for r in rows))
    if not partial:
        assert len(rows) == 320 and len(agg) == 64 and len(flat) == 20
        for name, data in [("trials", rows), ("summary", agg), ("flat", flat)]:
            judge.write(ROOT / (name + ".csv"), data)
    return rows, agg, flat


if __name__ == "__main__":
    build("--partial" in sys.argv)
