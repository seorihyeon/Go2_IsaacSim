"""Independent contact, geometry, action, optimality and traversal checks on the actual runs."""

import hashlib, json, sys, zipfile
import numpy as np
from experiment import ROOT, EVAL, CASES, V27, LIMIT, START, trial_path, perturb
from evaluate import rms, write
from features import UNITS
from controller import ContactMPC, TOL, CHANGE

sys.path.insert(0, str(ROOT.parents[2] / "work" / "go2_unitree_v22"))
import score


def check_hashes():
    for mode in ("mpc", "collect", "transition"):
        scene = json.loads((ROOT / (mode + "_scene.json")).read_text())
        for name, digest in scene["hashes"].items():
            file = {"foot_control.py": V27 / name, "score.py": score.__file__}.get(name, ROOT / name)
            from pathlib import Path

            actual = hashlib.sha256(Path(file).read_bytes()).hexdigest()
            if actual != digest:
                assert mode != "transition"
                with zipfile.ZipFile(ROOT / "original_runs.zip") as archive:
                    assert hashlib.sha256(archive.read(name)).hexdigest() == digest
        assert scene["dt"] == 0.005 and scene["geometry"] == score.geom


def check_moves(z, b, feet, model):
    stop = int(z["stop"])
    a = z["decisions"]
    ix = np.arange(600, stop, 4)
    np.testing.assert_array_equal(ix, a[:, 0])
    np.testing.assert_array_equal(a[:, 1], ((ix - 400) // 4) % 20)
    y = a[:, 4:-1]
    f = z["normal"].astype(float)
    f = (f[ix - 3] + f[ix - 2] + f[ix - 1] + f[ix]) / 4
    np.testing.assert_allclose(f[:, :, 0], y[:, 24:28], atol=1.0e-5)
    np.testing.assert_allclose(np.maximum(f[:, :, 2], 0), y[:, 20:24], atol=1.0e-5)
    weights = f[:, :, 2] * (f[:, :, 2] >= 5)
    np.testing.assert_array_equal(weights > 0, y[:, 16:20])
    valid = weights.sum(1) > 0
    dist = (b[ix - 1, 2, None] - feet[ix - 1, :, 2] + 0.022) * 1000
    measured = (weights * dist).sum(1)[valid] / weights.sum(1)[valid]
    np.testing.assert_allclose(measured, y[valid, 14], atol=0.02, rtol=0)
    u = z["u"][ix]
    normalized = u / LIMIT
    assert abs(normalized).max() <= 1 + 1.0e-10
    assert abs(np.diff(normalized, axis=0)).max() <= 1.0 / 3 + 1.0e-10
    np.testing.assert_allclose(z["u"][600:stop], np.repeat(u, 4, axis=0)[: stop - 600])
    np.testing.assert_array_equal(u[:3], 0)
    assert not np.any(z["u"][stop:])
    if model.transition:
        spread = np.array(
            [np.ptp(row[mask > 0]) if np.any(mask > 0) else 0 for row, mask in zip(dist, weights)]
        )
        cue = (spread >= 25) | (np.max(abs(f[:, :, 0]), 1) >= 5)
        triggered = np.convolve(cue.astype(int), np.ones(20))[: len(cue)] > 0
        active = triggered & valid & (np.linalg.norm(y[:, 12:14], axis=1) <= 35)
        active[:3] = False
        np.testing.assert_array_equal(a[:, 2], active)
        if not np.any(z["step_force"][400:stop]):
            assert not u.any()
        else:
            assert np.max(abs(u)) > 0.01
            first = np.flatnonzero(np.any(z["step_force"][400:stop], axis=(1, 2)))[0] + 400
            assert not z["u"][:first].any()
    else:
        assert np.max(abs(u)) > 0.01
    # Verify optimality via KKT on a horizon with five repeated actions.
    worst = 0.0
    for i in range(3, len(ix)):
        prev = normalized[i - 1]
        if not a[i, 2]:
            np.testing.assert_allclose(
                normalized[i], np.sign(prev) * np.maximum(abs(prev) - 1 / 3, 0), atol=1e-12
            )
            continue
        p = int(a[i, 1])
        x = np.r_[
            ((y[i - 3 : i + 1] - model.mean[(np.arange(-3, 1) + p) % 20]) / UNITS).ravel(),
            normalized[i - 3 : i].ravel(),
        ]
        delta = normalized[i]
        e = (x @ model.A[p] + np.tile(delta, 5) @ model.B[p]).reshape(5, 16)
        g = (
            (model.B[p] @ (e / TOL**2 / 5).ravel()).reshape(5, 12).sum(0)
            + model.effort * delta
            + CHANGE * (delta - prev)
        )
        clipped = np.clip(delta - g, np.maximum(-1, prev - 1 / 3), np.minimum(1, prev + 1 / 3))
        worst = max(worst, float(np.max(abs(clipped - delta))))
    assert worst < 1.0e-6 and a[:, 3].min() > -1.0e-8
    return dict(
        n=len(ix),
        active=int(a[:, 2].sum()),
        rms_mm=rms(u),
        peak_mm=abs(u).max(),
        limit_pct=100 * (abs(normalized) > 0.999999).mean(),
        p95_ms=np.percentile(a[:, -1], 95),
        max_ms=max(a[:, -1]),
        kkt=worst,
    )


def verify():
    check_hashes()
    models = {key: ContactMPC(transition=key == "transition") for key in ("mpc", "transition")}
    rows = []
    controls = []
    for mode in ("train", "hold", "zero", "mpc", "transition"):
        for h, d in CASES[mode] if mode in ("train", "hold") else EVAL:
            path = trial_path(mode, h, d)
            r = score.score(path)
            b, feet, stop, _ = score.load(path)
            with np.load(path) as z:
                assert str(z["mode"]) == mode and np.isfinite(z["tau"]).all()
                np.testing.assert_allclose(z["u"], z["applied"], atol=1e-10, rtol=0)
                assert not z["u"][:START].any()
                if mode in ("train", "hold"):
                    np.testing.assert_allclose(
                        z["u"][START:stop], np.repeat(perturb(h, d), 4, axis=0)[: stop - START]
                    )
                if mode == "zero":
                    assert not z["u"].any()
                if mode in models:
                    controls.append(
                        dict(mode=mode, cm=h, start=d, **check_moves(z, b, feet, models[mode]))
                    )
                if h and r["straight"]:
                    assert z["step_force"][400:stop, :, 2].max() > 40
                sl = slice(680, min(1120, stop))
                r["vx_err_mps"] = rms(z["vel"][sl, 0] - 0.5)
                r["tilt_rms_deg"] = rms(
                    np.degrees(np.arccos(np.clip(1 - 2 * (b[sl, 3] ** 2 + b[sl, 4] ** 2), -1, 1)))
                )
                r["clipped_pct"] = z["saturated"][400:stop].mean() * 100
                rows.append(dict(mode=mode, **r))
    write("trials.csv", rows)
    write("actions.csv", controls)
    summary = []
    for h in sorted({a for a, b in EVAL}):
        for mode in ("zero", "mpc", "transition"):
            group = [r for r in rows if r["mode"] == mode and r["cm"] == h]
            item = dict(
                cm=h,
                controller=mode,
                n=len(group),
                straight=sum(r["straight"] for r in group),
                blocked=sum(r["status"] == "blocked" for r in group),
                tips=sum(r["status"] == "tip" for r in group),
                peak_tilt_mean=np.mean([r["tilt_max_deg"] for r in group]),
                peak_tilt_min=min(r["tilt_max_deg"] for r in group),
                peak_tilt_max=max(r["tilt_max_deg"] for r in group),
                tilt_rms=rms([r["tilt_rms_deg"] for r in group]),
                vx_err=rms([r["vx_err_mps"] for r in group]),
            )
            summary.append(item)
            print(h, mode, *[round(float(x), 3) for x in list(item.values())[2:]])
    write("summary.csv", summary)


if __name__ == "__main__":
    verify()
