"""Check simulation conditions, actual gait and outcomes independently of tables."""

import json, sys
import numpy as np
from lift_stats import ROOT, FOLDERS, LEGS, read_csv, judge, v24, V24
import verify
import gait


def check_gait(scene, path, mm):
    # The vertical IK command is independent of speed, orientation and torque feedback.
    # Recover all four foot z references from the recorded angles with direct link rotations.
    with np.load(path) as z:
        qref = z["ref"].astype(float)
        stop = int(z["stop"])
        assert str(z["sha"]) == v24.SHA
        if mm != 41:
            assert int(z["lift_mm"]) == mm
        assert np.isfinite(z["command"]).all()
    hip, thigh, knee = qref.transpose(2, 0, 1)
    reach = 0.213 * np.cos(thigh) + 0.213 * np.cos(thigh + knee) - 0.002 * np.sin(thigh + knee)
    observed_z = np.sin(hip) * np.array([0.0955, -0.0955, 0.0955, -0.0955]) - np.cos(hip) * reach
    time = np.arange(400, stop) - 400
    phase = ((time[:, None] + np.array([0, 40, 40, 0])) % 80) / 80
    ramp = np.minimum(time / 160, 1)
    wave = np.where(phase > 0.62, (1 - np.cos(2 * np.pi * (phase - 0.62) / 0.38)) / 2, 0.0)
    expected = np.full_like(observed_z, -0.298)
    expected[400:stop] += mm / 1000 * (3 * ramp**2 - 2 * ramp**3)[:, None] * wave
    err = np.abs(observed_z - expected).max()
    assert err < 1e-6, (path.name, err, mm)
    assert np.all(qref >= np.array(scene["lo"]) - 1e-5) and np.all(qref <= np.array(scene["hi"]) + 1e-5)
    return err


def verify_data(rows):
    scene = json.loads((V24 / "up_scene.json").read_text())
    errors = []
    for mm, folder in FOLDERS.items():
        assert json.loads((folder / "up_scene.json").read_text()) == scene
        batch = [r for r in rows if int(r["lift_mm"]) == mm]
        verify.ROOT = folder
        gait.LIFT = mm / 1000
        for r in batch:
            path = folder / "raw" / (r["id"] + ".npz")
            errors.append(check_gait(scene, path, mm))
            verify.check(scene, r)
            _, feet, _, _ = judge.load(path)
            for i, leg in enumerate(LEGS):
                assert abs((feet[-1, i, 0] - 0.022) * 100 - float(r[leg + "_margin_cm"])) < 1e-5
        print("Verified", mm, len(batch), flush=True)
    print("Largest vertical target error (m)", max(errors))


def check_tables():
    rows = read_csv(ROOT / "trials.csv")
    summary = read_csv(ROOT / "summary.csv")
    assert len(rows) == 400 and len(summary) == 80
    for mm in FOLDERS:
        for cm in range(16):
            matches = [r for r in rows if int(r["lift_mm"]) == mm and int(r["cm"]) == cm]
            assert len(matches) == 5 and {r["id"] for r in matches} == set(v24.cases("up", cm))
            (s,) = [s for s in summary if int(s["lift_mm"]) == mm and int(s["cm"]) == cm]
            assert int(s["passed"]) == sum(r["status"] == "pass" for r in matches)
            assert int(s["strict"]) == sum(int(r["straight"]) for r in matches)
    return rows


if __name__ == "__main__":
    if "--partial" in sys.argv:
        from lift_stats import build

        rows = build(True)[0]
    else:
        rows = check_tables()
    verify_data(rows)
