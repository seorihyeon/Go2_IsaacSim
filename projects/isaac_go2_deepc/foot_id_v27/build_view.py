"""Generate a self-contained Korean experiment viewer. The chart data come from saved holdouts."""

import json, csv
import numpy as np
from records import ROOT, Y_NAMES


def rows(name):
    with (ROOT / name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def pack():
    cfg = json.loads((ROOT / "model.json").read_text())
    pred = np.load(ROOT / "predictions.npz")
    data = np.load(ROOT / "signals.npz")
    scores = rows("scores.csv")
    tests = {}
    for name in ["test0", "test1", "test2"]:
        idx = list(data["names"]).index(name)
        tests[name] = dict(u=data["u"][idx].round(5).tolist(), y=data["y"][idx].round(6).tolist())
        for key in ["ar", cfg["selected"]]:
            tests[name][key] = {
                str(20 * h): pred[name + "_" + key][:, h - 1].round(6).tolist() for h in (1, 3, 5, 10)
            }
    return dict(
        selected=cfg["selected"],
        tests=tests,
        channels=Y_NAMES,
        scores=scores,
        transfer=rows("transfer.csv"),
        origins=pred["origins"].tolist(),
    )


if __name__ == "__main__":
    html = (ROOT / "template.html").read_text(encoding="utf-8-sig")
    (ROOT / "report.html").write_text(
        html.replace("/*DATA*/", json.dumps(pack(), separators=(",", ":"), allow_nan=False)),
        encoding="utf8",
    )
