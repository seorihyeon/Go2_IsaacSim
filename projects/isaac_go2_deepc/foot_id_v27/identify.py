"""Selection on development runs only. Fixed scoring at four open-loop horizons."""

import json
import numpy as np
from arx import Model, fit, forecasts
from records import ROOT, load, write, PERIOD, GROUPS, Y_NAMES, U_NAMES
from protocol import TRIALS, N

HORIZONS = (1, 3, 5, 10)
ORIGINS = np.arange(3, N - max(HORIZONS) + 1)
TARGETS = ORIGINS[:, None] + np.arange(1, max(HORIZONS) + 1)
KINDS = {"ar": (False, True), "global_arx": (True, False), "periodic_arx": (True, True)}


def runs(prefix):
    return {name: load(name)[:2] for name in TRIALS if name.startswith(prefix)}


def rmse(err):
    return float(np.sqrt(np.mean(err**2)))


def select():
    train = runs("fit")
    dev = runs("dev")
    us, ys = [np.stack(a) for a in zip(*train.values())]
    assert len(train) == 8 and len(dev) == 2
    settings = []
    configs = {}
    for kind, (use_input, periodic) in KINDS.items():
        best = np.inf
        for order in [1, 2, 3, 4]:
            for alpha in [0.0003, 0.003, 0.03, 0.3]:
                m = fit(us, ys, PERIOD, order, alpha, use_input, periodic)
                radius = m.cycle_radius()
                if radius >= 1:
                    settings.append(
                        dict(kind=kind, order=order, alpha=alpha, radius=radius, dev_rmse=None)
                    )
                    continue
                errors = []
                for u, y in dev.values():
                    pred = forecasts(m, u, y, ORIGINS, max(HORIZONS))
                    errors.append(((pred - y[TARGETS]) / m.scale)[:, np.array(HORIZONS) - 1, :])
                score = rmse(np.stack(errors))
                row = dict(kind=kind, order=order, alpha=alpha, radius=radius, dev_rmse=score)
                settings.append(row)
                if score < best:
                    best = score
                    configs[kind] = row
                    m.save(ROOT / (kind + ".npz"))
        if kind not in configs:
            raise RuntimeError(f"No stable setting for {kind}")
        print(configs[kind], flush=True)
    write("selection.csv", settings)
    chosen = min(["global_arx", "periodic_arx"], key=lambda k: configs[k]["dev_rmse"])
    config = {
        "selected": chosen,
        "settings": configs,
        "fit": list(train),
        "dev": list(dev),
        "period": PERIOD,
        "dt_s": 0.02,
        "u": U_NAMES,
        "y": Y_NAMES,
        "legs": ["FL", "FR", "RL", "RR"],
        "horizons_ms": [20 * h for h in HORIZONS],
    }
    (ROOT / "model.json").write_text(json.dumps(config, indent=2), encoding="utf8")
    # Check finite input excitation (u[k], ..., u[k-3]) without crossing runs.
    x = np.concatenate([us[:, 3 - i : N - i, :] for i in range(4)], axis=-1).reshape(-1, 48)
    x /= x.std(0)
    s = np.linalg.svd(x, compute_uv=False)
    assert np.linalg.matrix_rank(x) == 48
    print("Input history rank", len(s), "condition", s[0] / s[-1])
    return config


def evaluate():
    config = json.loads((ROOT / "model.json").read_text())
    models = {k: Model.load(ROOT / (k + ".npz")) for k in KINDS}
    main = models[config["selected"]]
    rows = []
    by_channel = []
    saved = {}
    for name, (u, y) in runs("test").items():
        gt = y[TARGETS]
        preds = {k: forecasts(m, u, y, ORIGINS, 10) for k, m in models.items()}
        preds["phase"] = main.mean[TARGETS % PERIOD]
        preds["hold"] = np.broadcast_to(y[ORIGINS, None], gt.shape)
        saved[name + "_truth"] = gt
        for key, pred in preds.items():
            assert np.isfinite(pred).all()
            saved[name + "_" + key] = pred
            for h in HORIZONS:
                err = pred[:, h - 1] - gt[:, h - 1]
                row = dict(
                    trial=name,
                    model=key,
                    horizon_ms=20 * h,
                    n=len(err),
                    **{label: rmse(err[:, idx]) for label, idx in GROUPS.items()},
                )
                rows.append(row)
                by_channel.append(
                    dict(
                        trial=name,
                        model=key,
                        horizon_ms=20 * h,
                        **{label: rmse(err[:, i]) for i, label in enumerate(Y_NAMES)},
                    )
                )
    saved["origins"] = ORIGINS
    np.savez_compressed(ROOT / "predictions.npz", **saved)
    write("scores.csv", rows)
    write("channels.csv", by_channel)
    print("Chosen", config["selected"])
    for key in ["phase", "hold", *KINDS]:
        for h in HORIZONS:
            vals = [r for r in rows if r["model"] == key and r["horizon_ms"] == 20 * h]
            assert len(vals) == 3
            print(key, h * 20, *[round(rmse(np.array([r[label] for r in vals])), 5) for label in GROUPS])
    return rows


if __name__ == "__main__":
    select()
    evaluate()
