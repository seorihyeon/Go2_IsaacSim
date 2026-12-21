"""Held-out prediction checks. Score both models at identical times, using planned inputs."""

import csv
import numpy as np
from experiment import ROOT, V27, CASES, trial_path
from features import NY, ORDER, HORIZON
from identify import read, window, arx


def write(name, rows):
    with (ROOT / name).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)


def rms(error):
    return float(np.sqrt(np.mean(np.square(error))))


def run():
    orig = arx.Model.load(V27 / "periodic_arx.npz")
    with np.load(ROOT / "model.npz") as z:
        mean, A, B, ref = [z[k] for k in ("mean", "A", "B", "ref")]
    rows = []
    for h, d in [(0, i) for i in range(3)] + CASES["hold"]:
        r = read(trial_path("hold", h, d)) if h else read(V27 / "raw" / f"test{d}.npz", True)
        y, u, phase, height = r
        p, x, U, truth, k = window(r, mean)
        # 2.4...3.4 s after gait start for step runs (51 forecasts per trial).
        valid = (k >= 70) & (k <= 120) if h else np.ones(len(k), bool)
        assert not h or valid.sum() == 51, (h, d, k[-1])
        p, x, U, truth, k = (v[valid] for v in (p, x, U, truth, k))
        prev = y[:, :NY].copy()
        prev[:, 14] = height
        previous = []
        current = []
        no_force = []
        zero_plan = []
        for i, j in enumerate(k):
            phi = p[i]
            previous.append(
                orig.predict(
                    int(phi), prev[j - ORDER + 1 : j + 1], u[j - ORDER + 1 : j], u[j : j + HORIZON]
                )
            )
            free = ref[phi] + U[i] @ B[phi]
            zero_plan.append((ref[phi] + x[i] @ A[phi]).reshape(HORIZON, NY))
            current.append((free + x[i] @ A[phi]).reshape(HORIZON, NY))
            mask = x[i].copy()
            mask[: ORDER * y.shape[1]].reshape(ORDER, -1)[:, 16:28] = 0
            no_force.append((free + mask @ A[phi]).reshape(HORIZON, NY))
        for name, pred in [
            ("v27", previous),
            ("mixed", current),
            ("masked", no_force),
            ("zero_plan", zero_plan),
        ]:
            err = np.array(pred) - truth
            if name == "v27":
                err[:, :, 14] = np.array(pred)[:, :, 14] - height[k[:, None] + np.arange(1, HORIZON + 1)]
            for j in (0, 2, 4):
                e = err[:, j]
                rows.append(
                    dict(
                        cm=h,
                        id=d,
                        model=name,
                        ms=20 * (j + 1),
                        windows=len(e),
                        feet_mm=rms(e[:, :12]),
                        roll_deg=rms(e[:, 12]),
                        pitch_deg=rms(e[:, 13]),
                        height_type="world" if name == "v27" else "support",
                        height_mm=rms(e[:, 14]),
                        vx_mps=rms(e[:, 15]),
                    )
                )
    write("prediction.csv", rows)
    for h in (0, 8, 10, 11):
        for name in ("v27", "mixed", "masked", "zero_plan"):
            subset = [r for r in rows if r["model"] == name and r["ms"] == 100 and r["cm"] == h]
            print(
                h,
                name,
                *(
                    round(rms([r[col] for r in subset]), 4)
                    for col in ("feet_mm", "roll_deg", "pitch_deg", "height_mm", "vx_mps")
                ),
            )


if __name__ == "__main__":
    run()
