"""Rebuild signed responses from joint angles, verify stamps, zero repeats and source hashes."""

import hashlib, json, sys, zipfile
import numpy as np
from design import ROOT, V28, source, schedule, LEGS
from matching import records
from summarize import raw

sys.path.insert(0, str(V28.parent / "classical_walk_v23"))
import gait


def verify():
    for name, version in [
        ("scene", "first_run.zip"),
        ("balanced_scene", "second_run.zip"),
        ("recheck_scene", None),
    ]:
        meta = json.loads((ROOT / (name + ".json")).read_text())
        for key, value in meta["hashes"].items():
            path = {
                "score.py": ROOT.parents[2] / "work/go2_unitree_v22/score.py",
                "foot_control.py": V28.parent / "foot_id_v27/foot_control.py",
            }.get(key, ROOT / key)
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest != value:
                assert version
                with zipfile.ZipFile(ROOT / version) as a:
                    assert hashlib.sha256(a.read(key)).hexdigest() == value
        assert meta["dt"] == 0.005
    ref = raw()
    p = 0
    errors = []
    for key, channels in schedule().items():
        h, d, k = key
        z, src, _ = records(key, channels)
        assert z is not None
        assert z["source_sha"] == hashlib.sha256(source(h, d).read_bytes()).hexdigest()
        assert not z["inputs"][0].any() and not z["inputs"][-1].any()
        assert np.all(np.count_nonzero(z["inputs"][1:-1], axis=1) == 1)
        assert not np.any(z["pose"][:, :4] != z["pose"][0, :4])
        for j in sorted(channels):
            leg = j // 3
            pos, neg = [np.flatnonzero(z["inputs"][:, j] * sign > 0).item() for sign in (1, -1)]
            size = [1.0, 2.0 / 3.0, 1.0][j % 3]
            np.testing.assert_allclose(
                z["applied"][[pos, neg], :, j], np.array([[size] * 20, [-size] * 20]), atol=1e-10
            )
            for step in range(1, 6):
                r = ref[p]
                assert (r["cm"], r["start"], r["tick"], r["ms"], r["axis"], r["leg"]) == (
                    h,
                    d,
                    k,
                    step * 20,
                    "xyz"[j % 3],
                    LEGS[leg],
                )
                q = z["q"][[pos, neg, 0], 3 + step * 4].astype(float)
                qp, qn, q0 = [gait.fk_jacobian(joints)[0].ravel()[j] * 1000 for joints in q]
                errors.extend([qp - q0 - r["plus_local_mm"], qn - q0 - r["minus_local_mm"]])
                fz = z["normal"][:, step * 4 : step * 4 + 4, leg, 2].astype(float).sum(1) / 4
                assert abs(r["force_gain"] - (fz[pos] - fz[neg]) / (2 * size)) < 1.0e-9
                p += 1
    assert p == len(ref) == 5490
    largest = float(np.max(np.abs(errors)))
    print(p, "response rows, largest FK difference (mm)", largest)
    assert largest < 0.02


if __name__ == "__main__":
    verify()
