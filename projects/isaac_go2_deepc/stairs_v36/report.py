"""Build a self-contained sagittal view of the actual PhysX trajectories."""

import json, csv, base64
import numpy as np
from audit import ROOT, path, judge, HEIGHTS, SHIFTS, DISTS


def pack(p):
    root, ball, stop, head = judge.load(p)
    with np.load(p) as z:
        idx = np.unique(np.r_[np.arange(399, len(root) - 1, 8), len(root) - 2])
        pose = z["links"][idx]
        body = np.concatenate(
            [
                pose[:, [1, 2, 4, 5, 6, 7, 9, 10, 11, 12, 13, 14], :3],
                ball[idx],
                head[idx, None],
                root[idx, None, :3],
            ],
            axis=1,
        )
        pos = body[:, :, [0, 2]].reshape(len(idx), 36) * 1000
        fz = z["normal"][idx + 1, :, 2]
        level = z["progress"][idx + 1]
        tilt = np.degrees(
            2 * np.arcsin(np.minimum(1, np.linalg.norm(root[idx, 3:5], axis=1)))
        )
        frame = np.column_stack((pos, fz, level, tilt * 10, idx - 399))
        assert frame.shape[1] == 46 and abs(frame).max() < 32767
        return base64.b64encode(np.rint(frame).astype("<i2").tobytes()).decode("ascii")


def read(name):
    with (ROOT / name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def series(run, rows):
    cases = {}
    for r in rows:
        a, h, d = map(int, (r["advance_cm"], r["cm"], r["start_cm"]))
        fn = path(a, h, d, run)
        cases[f"{h}-{a}-{d}"] = dict(
            ok=int(r["straight"]),
            status=r["status"],
            drive=float(r["drive_s"]),
            tilt=round(float(r["tilt_max_deg"]), 1),
            frames=pack(fn),
        )
    return cases


def build(main, repeat, filename):
    assert (
        len(main) == len(HEIGHTS) * len(SHIFTS) * len(DISTS)
        or filename != "report.html"
    )
    data = dict(main=series("main", main), repeat=series("repeat", repeat))
    assert len(data["main"]) == len(main) and len(data["repeat"]) == len(repeat)
    page = (ROOT / "template.html").read_text(encoding="utf-8")
    assert page.count("__DATA__") == 1
    (ROOT / filename).write_text(
        page.replace("__DATA__", json.dumps(data, separators=(",", ":"))),
        encoding="utf-8",
    )


if __name__ == "__main__":
    build(
        read("trials.csv"),
        read("repeat.csv") if (ROOT / "repeat.csv").exists() else [],
        "report.html",
    )
