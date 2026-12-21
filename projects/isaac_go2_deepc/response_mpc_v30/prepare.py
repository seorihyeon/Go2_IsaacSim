"""Compile paired measurements into an online bank without terrain or timing labels."""

import csv, hashlib, json
import numpy as np
from plan import ROOT, V29, V28, DISTS
from kernel import Bank, FIELDS, NY, HORIZON, collapse
from experiment import LIMIT


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read():
    with (V29 / "response.csv").open(encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    with np.load(V29 / "response.npz") as z:
        raw = z["gain"]
        assert list(z["names"][12:15]) == ["roll_deg", "pitch_deg", "vx_mps"]
        old = z["v28"]
    assert len(rows) == len(raw) == 1098 * HORIZON
    key = lambda r: tuple(r[c] for c in ("cm", "start", "tick", "phase", "channel"))
    for i in range(0, len(rows), HORIZON):
        seq = rows[i : i + HORIZON]
        assert len(set(map(key, seq))) == 1
        assert [int(x["ms"]) for x in seq] == [20, 40, 60, 80, 100]
        assert np.isclose(float(seq[0]["mm"]), LIMIT[int(seq[0]["channel"])] / 3)
    rows = rows[::HORIZON]
    values = lambda c: np.array([int(x[c]) for x in rows])
    p, c = values("phase"), values("channel")
    f = np.array(
        [
            [[float(x[leg + "_initial_" + a]) for a in ("Fx", "Fz")] for leg in ("FL", "FR", "RL", "RR")]
            for x in rows
        ]
    )
    B = np.load(V28 / "model.npz")["B"]
    prev = collapse(B)[p, c]
    np.testing.assert_allclose(prev, old.reshape(-1, 5, NY), atol=1e-10)
    slope = prev.copy()
    slope[:, :, FIELDS] = raw[:, :15].reshape(-1, 5, 15)
    np.testing.assert_allclose(
        slope[np.arange(len(p)), 0, c], [float(r["local_gain"]) for r in rows], atol=1.0e-7
    )
    assert np.isfinite(slope).all()
    return (
        B,
        dict(phase=p, channel=c, force=f, slope=slope),
        values("start"),
        values("cm"),
        values("core"),
    )


def compile_bank():
    B, data, start, cm, core = read()
    np.savez(ROOT / "responses.npz", **data)
    meta = {
        k.name: sha(k)
        for k in [
            V29 / "response.csv",
            V29 / "response.npz",
            V28 / "model.npz",
            ROOT / "responses.npz",
            ROOT / "kernel.py",
            ROOT / "prepare.py",
        ]
    }
    (ROOT / "inputs.json").write_text(json.dumps(meta, indent=2))
    return B, data, start, cm, core


def evaluate(B, data, start, cm, core):
    truth = data["slope"]
    p, c, f = data["phase"], data["channel"], data["force"]
    prev = collapse(B)[p, c]
    pred = np.full_like(truth, np.nan)
    for d in DISTS:
        bank = Bank(B, **{k: v[start != d] for k, v in data.items()})
        for i in np.flatnonzero(start == d):
            pred[i] = bank.update(p[i], f[i])[0][c[i]]
    assert np.isfinite(pred).all()
    rows = []
    for group, ix in [
        ("flat", (cm == 0) & (core == 1)),
        ("steps", (cm > 0) & (core == 1)),
        ("extra", (cm > 0) & (core == 0)),
    ]:
        for t in range(5):
            for name, y in [("v28", prev), ("v30", pred)]:
                e = (y[:, t] - truth[:, t]) * LIMIT[c, None] / 3
                rms = lambda a: float(np.sqrt(np.mean(a**2)))
                folds = [rms(e[ix & (start == d), :12]) for d in DISTS if (ix & (start == d)).any()]
                row = dict(
                    group=group,
                    model=name,
                    ms=20 * (t + 1),
                    n=ix.sum(),
                    feet_mm=rms(e[ix, :12]),
                    min_mm=min(folds),
                    max_mm=max(folds),
                    roll_deg=rms(e[ix, 12]),
                    pitch_deg=rms(e[ix, 13]),
                    vx_mps=rms(e[ix, 15]),
                )
                rows.append(row)
                if t in (0, 4):
                    print(
                        group,
                        name,
                        row["ms"],
                        *(round(row[k], 5) for k in ("feet_mm", "roll_deg", "pitch_deg", "vx_mps")),
                    )
    with (ROOT / "model_check.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    evaluate(*compile_bank())
