"""Check raw files without using the shared v22 scoring function for the judgments."""

from evaluate import ROOT, V23, judge, SHA, DISTS, cases
import csv, json, sys
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(V23))
from gait import Trot


def check(scene, r):
    code = r["id"]
    dr, cm, cmd, d, angle = code.split("_")
    cm, d = int(cm), int(d)
    assert cmd == "50" and angle == "+00" and d in DISTS
    up = dr == "up"
    level = cm * 0.01
    edge = 0 if up else 6
    start, end = (0, level) if up else (level, 0)
    lane = 4 * cm
    with np.load(ROOT / "raw" / (code + ".npz")) as data:
        z = {k: data[k] for k in data.files}
    assert str(z["sha"]) == SHA
    for k in ["links", "ref", "q", "qd", "tau", "vel"]:
        assert np.isfinite(z[k]).all()
    p = z["links"].astype(float)
    root = p[:, 0]
    assert abs(root[0, 0] - (edge - d * 0.01)) < 0.001 and abs(root[0, 1] - lane) < 0.001
    assert abs(root[0, 2] - (0.5 + start)) < 0.002
    assert np.max(abs(z["tau"])) <= 23.401
    assert np.max(abs(z["ref"] - np.clip(z["ref"], scene["lo"], scene["hi"]))) < 1e-5
    stop = int(z["stop"])
    assert stop == len(root) - 300
    assert abs((edge - root[399, 0]) * 100 - float(r["start_settled_cm"])) < 1e-5
    reached = np.flatnonzero(root[:stop, 0] >= edge - 0.4)
    if len(reached):
        i = reached[0]
        assert abs(np.diff(root[i - 40 : i + 1, 0]).mean() * 200 - float(r["approach_mps"])) < 1e-5
    else:
        assert not r["approach_mps"]
    assert np.all(z["command"][:400] == 0) and np.all(z["command"][560:stop] == 0.5)
    assert np.all(z["command"][stop:] == 0)
    upvect = Rotation.from_quat(root[:, 3:]).apply([0, 0, 1])
    theta = np.arccos(np.clip(upvect[:, 2], -1.0, 1.0)) * 180 / np.pi
    assert theta[399] < 10 and 0.15 < root[399, 2] - start < 0.40
    events = np.flatnonzero(
        (root[400:, 0] >= edge + 0.55) | (theta[400:] > 90) | (abs(root[400:, 1] - lane) > 1.4)
    )
    maxlen = round(200 * ((d + 55) / 50 + 3))
    assert stop == 400 + min(maxlen, events[0] + 1 if len(events) else maxlen), (stop, code)
    # Rotate the measured offset to the actual sphere centres using SciPy.
    feet = p[:, scene["feet"]]
    centers = feet[:, :, :3] + Rotation.from_quat(feet[:, :, 3:].reshape(-1, 4)).apply(
        [-0.002, 0, 0]
    ).reshape(-1, 4, 3)
    tail = centers[-100:]
    settled = (
        np.all(theta[-100:] <= 10)
        and np.all(np.abs(root[-100:, 2] - end - (root[399, 2] - start)) <= 0.055)
        and np.all(np.sum((root[-100:, :2] - root[-1, :2]) ** 2, axis=1) <= 0.05**2)
        and np.all(np.any(abs(tail[:, :, 2] - end - 0.022) <= 0.015, axis=0))
    )
    status = (
        "tip"
        if np.any(theta[400:] >= 60)
        else "lateral"
        if np.any(abs(centers[400:, :, 1] - lane) >= 1.85)
        else "blocked"
        if np.any(tail[:, :, 0] <= edge + 0.022)
        else "unstable"
        if not settled
        else "pass"
    )
    assert status == r["status"], code
    head = p[400:, 8, :3]
    projected = head[:, [0, 2]].copy()
    projected[:, 0] = (np.maximum if up else np.minimum)(projected[:, 0], edge)
    projected[:, 1] = np.minimum(projected[:, 1], level)
    clearance = min(head[:, 2].min(), np.linalg.norm(head[:, [0, 2]] - projected, axis=1).min()) - 0.047
    side = abs(root[400:, 1] - lane).max()
    assert int(r["straight"]) == int(status == "pass" and clearance > 0.001 and side <= 0.25)
    assert abs(1000 * clearance - float(r["head_gap_mm"])) < 0.0001
    # Run the actual v23 controller again on recorded observations.
    if d == 100 and (cm in (0, 4, 5, 12, 13, 14)):
        ctl = Trot(scene["mass"])
        for k in range(1, len(root)):
            base = z["links"][k - 1, 0].copy()
            base[1] -= lane
            base[2] -= start
            t = (k - 400) * 0.005
            out = ctl.step(
                t,
                0.50,
                (stop - 400) * 0.005 if k >= stop else 10.0,
                0.0,
                base,
                z["vel"][k],
                z["q"][k],
                z["qd"][k],
            )
            if k > 1:
                assert abs(out["tau"] - z["tau"][k]).max() < 0.00001, (code, k)
    return status


if __name__ == "__main__":
    scenes = [json.loads(f.read_text()) for f in ROOT.glob("*_scene.json")]
    assert scenes and all(s == scenes[0] for s in scenes)
    assert scenes[0]["geometry"] == judge.geom and scenes[0]["dt"] == 0.005
    expected = {
        key for dr in ("up", "down") for cm in range(int(dr == "down"), 16) for key in cases(dr, cm)
    }
    expected.update(f"down_{cm:02}_50_100_+00" for cm in [18, 21, 24, 27, 30, 33, 36, 40, 45, 50])
    with (ROOT / "trials.csv").open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == len(expected) == 165 and {a["id"] for a in rows} == expected
    for row in rows:
        check(scenes[0], row)
    print("Verified 165 trajectories and scene metadata. Replayed representative controls.")
