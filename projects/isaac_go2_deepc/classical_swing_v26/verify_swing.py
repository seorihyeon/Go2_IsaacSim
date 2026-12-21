"""Independent checks on the actual stored reference angles, state and outcomes."""

from pathlib import Path
import sys, json
import numpy as np
from swing_stats import V24, ROOT, FOLDERS, read_csv, v24, build
import swing
import verify as checks

assert Path(checks.__file__).parent == V24


def target_errors(path, name):
    # Reconstruct foot references with explicit serial rotations, including toe offset.
    with np.load(path) as z:
        a, b, c = z["ref"].astype(float).transpose(2, 0, 1)
        base = z["links"][:, 0].astype(float)
        vx = z["vel"][:, 0].astype(float)
        stop = int(z["stop"])
        assert int(z["lift_mm"]) == 120
    x = -0.213 * (np.sin(b) + np.sin(b + c)) - 0.002 * np.cos(b + c)
    radial = 0.213 * (np.cos(b) + np.cos(b + c)) - 0.002 * np.sin(b + c)
    height = np.sin(a) * np.array([0.0955, -0.0955, 0.0955, -0.0955]) - np.cos(a) * radial
    # Independent integer sample phases, with the same initial acceleration ramp.
    k = np.arange(400, stop)
    ramp = np.minimum(1.0, (k - 400) / 160.0)
    gain = ramp**2 * (3 - 2 * ramp)
    phase = ((k[:, None] + [0, 40, 40, 0]) % 80) / 80.0
    s = np.maximum(0.0, (phase - 0.62) / 0.38)
    rise = {"sine": 0.5, "hold20": 0.4, "hold40": 0.3, "box40": 0.3}[name]
    u = np.clip(0.5 - abs(s - 0.5), 0, rise) / rise
    lift = 0.06 * (1.0 - np.cos(np.pi * u))
    expected = np.full_like(height, -0.298)
    expected[k] += gain[:, None] * lift
    ez = abs(height - expected).max()
    # Integral velocity correction is accumulated at each sample, including saturation.
    trim = np.zeros(len(k) + 1)
    for i, delta in enumerate(0.008 * gain * (0.5 * gain - vx[k])):
        trim[i + 1] = min(0.12, max(-0.09, trim[i] + delta))
    qx, qy, qz, qw = base[k - 1, 3:].T
    pitch = np.arcsin(np.clip(2 * (qw * qy - qz * qx), -1, 1))
    t = np.clip((s - 0.3) / 0.4, 0, 1) if name == "box40" else s
    corr = 0.31 - phase + s * s * (3 - 2 * s)
    forward = 0.31 - phase + t * t * (3 - 2 * t)
    desired = (
        0.4 * gain[:, None] * (0.5 * forward + trim[1:, None] * corr)
        + 0.28 * np.clip(pitch, -0.18, 0.18)[:, None]
    )
    ex = abs(x[k] - desired).max()
    assert ez < 1e-6 and ex < 1e-6, (path, ez, ex)
    return [ex, ez]


def test_anchors():
    # Independent quarter swing targets at constant speed.
    gait = swing.gait
    for name in FOLDERS:
        swing.install(name)
        for phase in (0.1, 0.5, 0.62, 0.715, 0.81, 0.905, 0.99):
            t = 1.2 + phase * 0.4
            foot, support, cmd, stride, gain = gait.trajectory(t, 0.5, 10.0, 0.0)
            old = swing.original(t, 0.5, 10.0, 0.0)
            for i, value in enumerate([support, cmd, stride, gain], 1):
                np.testing.assert_array_equal(value, old[i])
            np.testing.assert_array_equal(foot[:, 1], old[0][:, 1])
            if phase <= 0.62:
                np.testing.assert_allclose(foot[0], old[0][0], atol=1e-12)
            if phase == 0.81:
                assert abs(foot[0, 2] + 0.178) < 1e-10
            if phase == 0.715:
                dx = 0 if name == "box40" else 0.03125
                assert abs(foot[0, 0] - (-0.081 + dx)) < 1e-10
                peak = {
                    "sine": 0.06,
                    "hold20": 0.08296100594,
                    "hold40": 0.11196152423,
                    "box40": 0.11196152423,
                }
                assert abs(foot[0, 2] + 0.298 - peak[name]) < 1e-9


def run(partial):
    test_anchors()
    if partial:
        rows, summary, _ = build(True)
    else:
        rows = read_csv(ROOT / "trials.csv")
        summary = read_csv(ROOT / "summary.csv")
        assert len(rows) == 320 and len(summary) == 64
    scene = json.loads((V24 / "up_scene.json").read_text())
    for name, folder in FOLDERS.items():
        assert json.loads((folder / "up_scene.json").read_text()) == scene
        checks.ROOT = folder
        swing.install(name)
        errors = []
        group = [r for r in rows if r["model"] == name]
        for h in range(16):
            batch = [r for r in group if int(r["cm"]) == h]
            if partial and not batch:
                continue
            if not partial:
                assert len(batch) == 5 and {r["id"] for r in batch} == set(v24.cases("up", h))
            (s,) = [r for r in summary if r["model"] == name and int(r["cm"]) == h]
            assert len(batch) == int(s["n"])
            assert sum(r["status"] == "pass" for r in batch) == int(s["passed"])
            assert sum(int(r["straight"]) for r in batch) == int(s["strict"])
            for r in batch:
                path = folder / "raw" / (r["id"] + ".npz")
                errors.append(target_errors(path, name))
                checks.check(scene, r)
        print("Checked", name, len(group), "max x,z errors (m)", np.max(errors, axis=0), flush=True)


if __name__ == "__main__":
    run("--partial" in sys.argv)
