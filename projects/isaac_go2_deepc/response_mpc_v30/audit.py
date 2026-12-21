"""Check dynamics logs against the recorded inputs, contact signals, and QP optimality."""

import json
import numpy as np
from bench import write, scenes, score
from plan import ROOT, V28, V29, DISTS, HEIGHTS, trial_path
from measured import ResponseMPC
from controller import CHANGE, TOL, solve_box
from features import UNITS
from experiment import LIMIT
from prepare import read, sha


def source_check():
    scenes()
    files = [
        V29 / "response.csv",
        V29 / "response.npz",
        V28 / "model.npz",
        ROOT / "responses.npz",
        ROOT / "kernel.py",
        ROOT / "prepare.py",
    ]
    assert {f.name: sha(f) for f in files} == json.loads((ROOT / "inputs.json").read_text())
    _, data, *_ = read()
    with np.load(ROOT / "responses.npz") as z:
        for k, y in data.items():
            np.testing.assert_array_equal(y, z[k])


def check(m, path):
    b, feet, stop, _ = score.load(path)
    with np.load(path) as z:
        a = z["decisions"]
        ix = np.arange(600, stop, 4)
        np.testing.assert_array_equal(ix, a[:, 0])
        np.testing.assert_array_equal(a[:, 1], ((ix - 400) // 4) % 20)
        y = a[:, 4:35]
        forces = z["normal"].astype(float)
        f = (forces[ix - 3] + forces[ix - 2] + forces[ix - 1] + forces[ix]) / 4
        np.testing.assert_allclose(f[:, :, 0], y[:, 24:28], atol=1.0e-6)
        w = np.maximum(f[:, :, 2], 0)
        np.testing.assert_allclose(w, y[:, 20:24], atol=1.0e-6)
        w[w < 5] = 0.0
        np.testing.assert_array_equal(w > 0, y[:, 16:20])
        valid = w.sum(1) > 0
        dist = (b[ix - 1, 2, None] - feet[ix - 1, :, 2] + 0.022) * 1000
        height = (w * dist).sum(1)[valid] / w.sum(1)[valid]
        np.testing.assert_allclose(height, y[valid, 14], atol=0.02, rtol=0)
        spread = np.array(
            [np.ptp(row[mask > 0]) if np.any(mask > 0) else 0 for row, mask in zip(dist, w)]
        )
        hit = (spread >= 25) | (np.max(abs(f[:, :, 0]), 1) >= 5)
        active = (
            (np.convolve(hit.astype(int), np.ones(20))[: len(ix)] > 0)
            & valid
            & (np.linalg.norm(y[:, 12:14], axis=1) <= 35)
        )
        active[:3] = False
        np.testing.assert_array_equal(a[:, 2], active)
        u = z["u"][ix]
        scale = u / LIMIT
        assert abs(scale).max() <= 1 + 1.0e-10
        assert abs(np.diff(scale, axis=0)).max() <= 1.0 / 3 + 1.0e-10
        np.testing.assert_allclose(z["u"][600:stop], np.repeat(u, 4, axis=0)[: stop - 600])
        np.testing.assert_array_equal(u[:3], 0)
    # Compare the saved optimum against the analytic gradient of the full cost,
    # and the action using the earlier flat response at the SAME history.
    alternative = []
    worst = 0.0
    for i in range(3, len(ix)):
        prev = scale[i - 1]
        if not active[i]:
            np.testing.assert_allclose(
                scale[i], np.sign(prev) * np.maximum(abs(prev) - 1 / 3, 0), atol=1e-12
            )
            continue
        p = int(a[i, 1])
        x = np.r_[
            ((y[i - 3 : i + 1] - m.mean[(np.arange(-3, 1) + p) % 20]) / UNITS).ravel(),
            scale[i - 3 : i].ravel(),
        ]
        G, mix = m.bank.update(p, f[i][:, [0, 2]])
        np.testing.assert_allclose(
            a[i, 35:37], [mix.mean(), np.linalg.norm(G - m.bank.prior[p])], atol=1.0e-8
        )
        free = x @ m.A[p]
        response = np.einsum("j,jto->to", u[i], G)
        e = free.reshape(5, 16) + response
        grad = (
            LIMIT * np.einsum("jto,to->j", G, e / TOL**2) / 5
            + m.effort * scale[i]
            + CHANGE * (scale[i] - prev)
        )
        projected = np.clip(scale[i] - grad, np.maximum(-1, prev - 1 / 3), np.minimum(1, prev + 1 / 3))
        worst = max(worst, float(np.max(abs(projected - scale[i]))))
        old = solve_box(m.H[p], m.linear[p] @ free - CHANGE * prev, prev)
        alternative.append(np.max(abs(old * LIMIT - u[i])))
    assert worst < 1.0e-6 and a[:, 3].min() > -1.0e-8
    return dict(
        n=len(ix),
        active=int(active.sum()),
        changed=sum(v > 1.0e-6 for v in alternative),
        peak_diff_mm=max(alternative, default=0.0),
        max_kkt=worst,
        peak_action_mm=abs(u).max(),
        above_pulse_blocks=int(np.any(abs(scale) > 1 / 3 + 1.0e-8, axis=1).sum()),
        p95_ms=np.percentile(a[:, -1], 95),
        max_ms=max(a[:, -1]),
    )


def run():
    source_check()
    m = ResponseMPC()
    rows = [
        dict(cm=h, start=d, **check(m, trial_path("response", h, d)))
        for h in sorted(HEIGHTS)
        for d in DISTS
    ]
    write("actions.csv", rows)
    print(
        "Samples / active / changed / outside identification amplitude",
        *[sum(r[c] for r in rows) for c in ("n", "active", "changed", "above_pulse_blocks")],
    )
    print("Worst projected gradient", max(r["max_kkt"] for r in rows))


if __name__ == "__main__":
    run()
