"""Unmodified model on previous v26 terrain runs. No outcomes used to select runs."""

import numpy as np
import json
from records import outputs, SCENE, write, GROUPS, ROOT
from foot_control import V26
from arx import Model, forecasts
from identify import HORIZONS, rmse


def transfer():
    src = V26 / "box40"
    config = json.loads((ROOT / "model.json").read_text())
    scene = json.loads((src / "up_scene.json").read_text())
    for key in ["links", "feet", "names", "dt", "mass", "lo", "hi"]:
        assert SCENE[key] == scene[key]
    models = {k: Model.load(ROOT / (k + ".npz")) for k in ("ar", config["selected"])}
    origins = np.arange(120, 171)  # 2.40..3.40 s in 20 ms intervals after walking begins
    rows = []
    for cm in [0, 6, 7, 8, 9, 10, 11]:
        for d in [92, 96, 100, 104, 108]:
            file = src / "raw" / f"up_{cm:02}_50_{d:03}_+00.npz"
            with np.load(file) as z:
                assert (
                    str(z["profile"]) == "box40" and str(z["swing_sha"]) == SCENE["hashes"]["swing.py"]
                )
                ix = 400 + 4 * np.arange(181)
                assert int(z["stop"]) > ix[-1]
                # v26 recorded poses AFTER integration but q and velocity BEFORE.
                y = outputs(z["links"][ix - 1].astype(float), z["vel"][ix, 0])
                q = z["q"][ix].astype(float)
                thigh, knee = q[:, :, 1], q[:, :, 2]
                x = -0.213 * (np.sin(thigh) + np.sin(thigh + knee)) - 0.002 * np.cos(thigh + knee)
                assert np.max(abs(x * 1000 - y[:, :12:3])) < 0.02
            u = np.zeros((180, 12))
            for key, m in models.items():
                preds = forecasts(m, u, y, origins, 10)
                for h in HORIZONS:
                    error = preds[:, h - 1] - y[origins + h]
                    rows.append(
                        dict(
                            cm=cm,
                            start_cm=d,
                            model=key,
                            horizon_ms=20 * h,
                            n=len(error),
                            **{label: rmse(error[:, idx]) for label, idx in GROUPS.items()},
                        )
                    )
    write("transfer.csv", rows)
    for cm in [0, 6, 7, 8, 9, 10, 11]:
        g = [
            r
            for r in rows
            if r["cm"] == cm and r["model"] == config["selected"] and r["horizon_ms"] == 100
        ]
        print(
            "cm",
            cm,
            "foot mm, roll/pitch deg, z mm, vx",
            *[
                round(rmse(np.array([a[k] for a in g])), 4)
                for k in ("feet_mm", "roll_deg", "pitch_deg", "height_mm", "vx_mps")
            ],
        )


if __name__ == "__main__":
    transfer()
