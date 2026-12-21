"""Build a standalone local comparison using only the saved trials."""

import json, csv
import numpy as np
from experiment import ROOT, EVAL, trial_path


def rows(path):
    with (ROOT / path).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def build():
    out = {}
    scores = {(r["mode"], int(r["cm"]), int(r["start_cm"])): r for r in rows("trials.csv")}
    for h, d in EVAL:
        runs = []
        for mode in ("zero", "mpc", "transition"):
            r = scores[mode, h, d]
            with np.load(trial_path(mode, h, d)) as z:
                k = np.arange(600, int(z["stop"]), 4)
                b = z["links"][k - 1, 0].astype(float)
                tilt = np.degrees(np.arccos(np.clip(1 - 2 * (b[:, 3] ** 2 + b[:, 4] ** 2), -1, 1)))
                forces = z["normal"][k[:, None] - np.arange(4)].mean(1)
                act = z["u"][k]
                data = np.column_stack(
                    [
                        b[:, 0] * 100,
                        tilt,
                        np.max(abs(act), axis=1),
                        np.max(abs(forces[:, :, 0]), axis=1),
                        forces[:, :, 2],
                        act[:, 2::3],
                    ]
                )
                ix = np.flatnonzero(abs(act).max(1) > 1e-8)
                runs.append(
                    dict(
                        status=r["status"],
                        straight=int(r["straight"]),
                        first=float(1 + ix[0] * 0.02) if len(ix) else None,
                        peak=round(float(r["tilt_max_deg"]), 1),
                        data=data.round(3).tolist(),
                    )
                )
        out[f"{h}-{d}"] = runs
    report = (ROOT / "template.html").read_text(encoding="utf8")
    for key, value in (
        ("RUNS", out),
        ("SUMMARY", rows("summary.csv")),
        ("PRED", rows("prediction.csv")),
    ):
        report = report.replace("@" + key + "@", json.dumps(value, separators=(",", ":")))
    (ROOT / "report.html").write_text(report, encoding="utf8")


if __name__ == "__main__":
    build()
