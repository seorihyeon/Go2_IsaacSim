"""Independent kinematic fixtures, finite differences and measured motion checks."""

import json
import numpy as np
from gait import ik, fk_jacobian, trajectory
from measure import ROOT, measure


def geometry():
    # Vertical upper link, horizontal lower link pointing forward. Sphere
    # offset -2 mm rotates to -2 mm in z for knee flexion -pi/2.
    p = np.array([[0.213, y, -0.215] for y in (0.0955, -0.0955, 0.0955, -0.0955)])
    expected = np.tile([0.0, 0.0, -np.pi / 2], (4, 1))
    np.testing.assert_allclose(ik(p), expected, atol=1e-12)
    np.testing.assert_allclose(fk_jacobian(expected)[0], p, atol=1e-12)
    try:
        ik(p + [0.3, 0, 0])
    except ValueError:
        pass
    else:
        raise AssertionError("Unreachable step accepted")
    q = expected + np.array([[0.1, 0.6, -0.1], [-0.1, 0.7, 0], [0.18, 0.82, -0.2], [-0.12, 0.53, 0.08]])
    _, J = fk_jacobian(q)
    for j, delta in enumerate(np.eye(3) * 1e-6):
        fd = (fk_jacobian(q + delta)[0] - fk_jacobian(q - delta)[0]) / 2e-6
        np.testing.assert_allclose(J[:, :, j], fd, atol=1e-9)
    # At phase .81 the rear right and front left reach the swing peak.
    feet = trajectory(1.124, 0.5, 6.4, 0)[0]
    np.testing.assert_allclose(feet[:, 2], [-0.257, -0.298, -0.298, -0.257], atol=1e-8)
    np.testing.assert_allclose(feet[:, 0], 0, atol=1e-8)


def trials():
    scene = json.loads((ROOT / "raw/scene.json").read_text())
    seen = set()
    for file in sorted((ROOT / "raw").glob("*.npz")):
        with np.load(file) as d:
            result, p, normal, tilt, _ = measure(d, scene)
            seen.add((float(d["speed"]), float(d["phase"])))
            assert result["pass_walk"] and result["fk_max_mm"] < 0.01
            # Compare to an independent integral of measured velocity at the base COM.
            integrated = np.sum(d["vel"][321:, 0, 0], dtype=float) * 0.005
            assert abs(integrated - result["travel_m"]) < 0.01
            assert abs(result["load_N"] - 15.019 * 9.81) < 1.0
            assert np.min(d["pose"][:, 0, 2]) > 0.27
            assert np.all(np.ptp(d["pose"][-100:, 0, :3], axis=0) < 0.005)
            assert np.max(abs(d["tau"])) <= 23.4001
            assert np.all((d["q"] > scene["lo"]) & (d["q"] < scene["hi"]))
            on = normal[480:1440] > 1
            assert np.mean(on[:, 0] == on[:, 3]) > 0.8 and np.mean(on[:, 1] == on[:, 2]) > 0.8
            # Every measured toe, including rear feet, has travelled with the body.
            assert np.min(p[-1, :, 0] - p[320, :, 0]) > 0.90 * result["travel_m"]
            print(file.stem, "ok")
    assert seen == {(v, ph) for v in (0.15, 0.3, 0.5) for ph in (0, 0.25, 0.5)}


if __name__ == "__main__":
    geometry()
    trials()
    print("VALIDATED")
