"""Check fresh 108 cm repeats against the sweep, without adding to its denominators."""

from swing_stats import ROOT, FOLDERS, SHA, judge
from verify_swing import target_errors, checks, swing
import json
import numpy as np


def run():
    scene = json.loads((ROOT / "recheck" / "up_scene.json").read_text())
    assert scene == json.loads((ROOT / "box40" / "up_scene.json").read_text())
    swing.install("box40")
    checks.ROOT = ROOT / "recheck"
    rows = []
    for cm in (7, 8, 10):
        code = f"up_{cm:02}_50_108_+00"
        path = checks.ROOT / "raw" / (code + ".npz")
        first = FOLDERS["box40"] / "raw" / path.name
        r = judge.score(path)
        b, f, k, _ = judge.load(path)
        r["start_settled_cm"] = -b[399, 0] * 100
        j = np.flatnonzero(b[:k, 0] >= -0.4)[0]
        r["approach_mps"] = (b[j, 0] - b[j - 40, 0]) / 0.2
        checks.check(scene, r)
        target_errors(path, "box40")
        with np.load(path) as a, np.load(first) as b:
            assert str(a["swing_sha"]) == str(b["swing_sha"]) == SHA and str(a["profile"]) == "box40"
            identical = np.array_equal(a["links"], b["links"])
        orig = judge.score(first)
        out = dict(
            id=code,
            original=orig["status"],
            repeat=r["status"],
            original_strict=orig["straight"],
            repeat_strict=r["straight"],
            original_tilt=orig["tilt_max_deg"],
            repeat_tilt=r["tilt_max_deg"],
            identical_links=int(identical),
        )
        print(out)
        rows.append(out)
    judge.write(ROOT / "recheck.csv", rows)


if __name__ == "__main__":
    run()
