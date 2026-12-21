"""Estimate a direct multi-horizon ARX. Each row uses only observations up to k."""

import numpy as np
from experiment import ROOT, V27, CASES, START, DTICKS, LIMIT, trial_path
from features import Observer, history, NY, PERIOD, ORDER, HORIZON, UNITS
import arx


def read(file, flat=False):
    with np.load(file) as z:
        if flat:
            ix = 880 + DTICKS * np.arange(601)
            absolute = z["pose"][ix, 0]
            u = z["u"][ix].reshape(-1, 12) * 1000
        else:
            ix = np.arange(START, int(z["stop"]), DTICKS)
            absolute = z["links"][ix - 1, 0]
            u = z["u"][ix]
            # No training on inverted or post-stop motion.
            tilt = np.degrees(np.arccos(np.clip(1 - 2 * np.sum(absolute[:, 3:5] ** 2, axis=1), -1, 1)))
            end = np.flatnonzero(tilt > 35)
            if len(end):
                ix = ix[: end[0]]
                absolute = absolute[: len(ix)]
        q = z["q"][ix]
        v = z["vel"][ix]
        normal = z["normal"][ix[:, None] - np.arange(DTICKS - 1, -1, -1)].astype(float).mean(1)
        obs = Observer()
        y = np.stack([obs.measure(a[3:], b, c, f) for a, b, c, f in zip(absolute, v, q, normal)])
        phase = ((ix - 400) // DTICKS) % PERIOD
        return y, u[: len(ix) - 1], phase, absolute[:, 2] * 1000


def window(record, mean):
    y, u, phase, _ = record
    k = np.arange(ORDER - 1, len(y) - HORIZON)
    ix = k[:, None] + np.arange(1 - ORDER, 1)
    ahead = k[:, None] + np.arange(HORIZON)
    x = history(y[ix], u[ix[:, :-1]], phase[k], mean)
    return phase[k], x, (u[ahead] / LIMIT).reshape(len(k), -1), y[ahead + 1, :NY], k


def response(flat):
    # Fit the causal input kernel on flat runs. Joint terrain regression below
    # learns disturbance propagation, avoiding spurious future-input correlations at impacts.
    ys, us, _, _ = zip(*flat)
    a = arx.fit(np.stack(us), np.stack(ys)[:, :, :NY], PERIOD, ORDER, 0.0003)
    assert a.cycle_radius() < 1.0
    gains = np.zeros((PERIOD, HORIZON * 12, HORIZON * NY))
    for p in range(PERIOD):
        y = a.mean[(p + np.arange(1 - ORDER, 1)) % PERIOD]
        for i in range(12):
            plan = np.zeros((HORIZON, 12))
            plan[0, i] = LIMIT[i]
            imp = (
                a.predict(p, y, np.zeros((ORDER - 1, 12)), plan)
                - a.mean[(p + np.arange(1, HORIZON + 1)) % PERIOD]
            )
            gains[p, i] = imp.ravel()
    for p in range(PERIOD):
        for t in range(1, HORIZON):
            gains[p, 12 * t : 12 * (t + 1), NY * t :] = gains[(p + t) % PERIOD, :12, : -NY * t]
    return gains


def fit():
    flat = [read(V27 / "raw" / f"fit{i}.npz", True) for i in range(8)]
    steps = [read(trial_path("train", h, d)) for h, d in CASES["train"]]
    mean = np.stack([r[0][:-1] for r in flat]).reshape(-1, PERIOD, len(UNITS)).mean(0)
    B = response(flat)
    p, x, u, y, k = [np.concatenate(v) for v in zip(*(window(r, mean) for r in flat + steps))]
    ref = mean[(np.arange(PERIOD)[:, None] + np.arange(1, HORIZON + 1)) % PERIOD, :NY].reshape(
        PERIOD, -1
    )
    e = y.reshape(len(k), -1) - ref[p]
    for i in range(PERIOD):
        e[p == i] -= u[p == i] @ B[i]
    # Shared slope plus regularized phase-specific corrections on the same features.
    ridge = np.eye(x.shape[1])
    shared = np.linalg.solve(x.T @ x + 8 * ridge, x.T @ e)
    A = []
    for i in range(PERIOD):
        a = x[p == i]
        residual = e[p == i] - a @ shared
        A.append(shared + np.linalg.solve(a.T @ a + 15 * ridge, a.T @ residual))
    print("fit counts", len(flat), len(steps), len(k), "windows", flush=True)
    np.savez(ROOT / "model.npz", mean=mean, A=A, B=B, ref=ref, counts=[len(r[1]) for r in flat + steps])


if __name__ == "__main__":
    fit()
