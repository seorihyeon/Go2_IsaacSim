"""Reconstruct input/output timing and predictions independently of the batch evaluator."""

import csv, json, hashlib
import numpy as np
from foot_control import V23, V26
from records import ROOT, RAW, SCENE
from arx import Model
import protocol


def direct(q):
    a, b, c = q.astype(float).transpose(2, 0, 1)
    x = -0.213 * (np.sin(b) + np.sin(b + c)) - 0.002 * np.cos(b + c)
    reach = 0.213 * (np.cos(b) + np.cos(b + c)) - 0.002 * np.sin(b + c)
    side = np.array([0.0955, -0.0955, 0.0955, -0.0955])
    y = side * np.cos(a) + reach * np.sin(a)
    z = side * np.sin(a) - reach * np.cos(a)
    return np.stack((x, y, z), axis=2)


def verify():
    for filename, digest in SCENE["hashes"].items():
        folder = {"gait.py": V23, "swing.py": V26}.get(filename, ROOT)
        assert hashlib.sha256((folder / filename).read_bytes()).hexdigest() == digest
    with np.load(RAW / "legacy.npz") as old, np.load(RAW / "zero.npz") as new:
        for key in ["pose", "vel", "q", "qd", "target", "ref", "tau", "command", "saturated"]:
            assert np.array_equal(old[key], new[key]), key
        for key in ["normal", "friction"]:
            assert np.array_equal(old[key][1:], new[key][1:])
    with np.load(ROOT / "signals.npz") as d:
        us, ys, names = d["u"], d["y"], list(d["names"])
    assert names == protocol.TRIALS and us.shape == (16, 600, 12) and ys.shape == (16, 601, 16)
    errors = []
    for j, name in enumerate(names):
        with np.load(RAW / (name + ".npz")) as z:
            assert np.isfinite(z["pose"]).all() and abs(z["tau"]).max() <= 23.401
            assert np.allclose(z["t"], np.arange(3760) * 0.005 - 2)
            assert np.allclose(z["command"][880:3280], 0.5)
            planned = protocol.signal(name)
            np.testing.assert_array_equal(z["u"][880:3280], np.repeat(planned, 4, axis=0))
            np.testing.assert_array_equal(us[j], planned.reshape(600, 12) * 1000)
            np.testing.assert_allclose(z["target"] - z["nominal"], z["u"], atol=1e-13)
            np.testing.assert_allclose(direct(z["ref"]), z["target"], atol=1e-10)
            err = abs(ys[j, :, :12] - direct(z["q"][880:3281:4]).reshape(601, 12) * 1000)
            errors.append(err.max())
            assert err.max() < 0.01, (name, err.max())
            if name == "single":
                for i in range(12):
                    block = us[j, 50 * i : 50 * i + 50]
                    assert np.flatnonzero(np.any(block != 0, axis=0)).tolist() == [i]
                    assert abs(block[:, i]).max() > 0.99 * [3, 2, 3][i % 3]
    print("Raw verified: 16 runs, largest link-vs-FK error mm", max(errors))
    cfg = json.loads((ROOT / "model.json").read_text())
    assert not (set(cfg["fit"]) & set(cfg["dev"]))
    models = {name: Model.load(ROOT / (name + ".npz")) for name in cfg["settings"]}
    for m in models.values():
        assert m.cycle_radius() < 1
    pred = np.load(ROOT / "predictions.npz")
    with (ROOT / "scores.csv").open(encoding="utf-8-sig") as f:
        scores = list(csv.DictReader(f))
    for name in ["test0", "test1", "test2"]:
        assert name not in cfg["fit"] + cfg["dev"]
        u, y = us[names.index(name)], ys[names.index(name)]
        for label, m in models.items():
            p = m.order
            for i in [3, 19, 20, 241, 590]:
                calc = m.predict(i % 20, y[i - p + 1 : i + 1], u[i - p + 1 : i], u[i : i + 10])
                np.testing.assert_allclose(calc, pred[name + "_" + label][i - 3], atol=1e-9)
            for h in [1, 3, 5, 10]:
                got = pred[name + "_" + label][:, h - 1]
                truth = y[3 + h : 591 + h]
                np.testing.assert_array_equal(truth, pred[name + "_truth"][:, h - 1])
                diff = got[:, :12] - truth[:, :12]
                expected = np.linalg.norm(diff) / np.sqrt(588 * 12)
                (row,) = [
                    s
                    for s in scores
                    if s["trial"] == name and s["model"] == label and int(s["horizon_ms"]) == h * 20
                ]
                assert abs(float(row["feet_mm"]) - expected) < 1e-10
    print("Independent saved model forecasts, time alignment and RMSE checked.")


if __name__ == "__main__":
    verify()
