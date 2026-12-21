"""Build a self-contained sagittal view of the actual PhysX trajectories."""

import json, csv, base64
import numpy as np
from verify_stairs import ROOT, V36, path, judge, HEIGHTS, SHIFTS, DISTS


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
        x, y, zz, w = root[idx, 3:7].T
        actual = -np.degrees(np.arcsin(np.clip(2 * (w * y - zz * x), -1, 1)))
        desired = -np.degrees(z["pose_ref"][idx + 1, 2])
        trace = np.column_stack((actual, desired))
        previews = []
        if "preview" in z:
            levels = z["progress"]
            for row in z["preview"]:
                tick = int(row[0])
                if row[1] > 1.54 or levels[tick].min() == 5:
                    continue
                changed = bool(np.any(abs(row[6:9] - row[12:15]) > 1.0e-10))
                previews.append(
                    [
                        tick - 400,
                        changed,
                        *np.round((0.32 + row[[6, 9]]) * 100, 2).tolist(),
                        *np.round(-np.degrees(row[[8, 11]]), 2).tolist(),
                    ]
                )
        return dict(
            frames=base64.b64encode(np.rint(frame).astype("<i2").tobytes()).decode(
                "ascii"
            ),
            pitch=np.round(trace, 2).tolist(),
            plans=previews,
        )


def read(name):
    with (ROOT / name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def series(run, rows):
    cases = {}
    for r in rows:
        a, h, d = map(int, (r["advance_cm"], r["cm"], r["start_cm"]))
        fn = (
            V36 / "main" / str(a) / path(a, h, d).name
            if run == "v36"
            else path(a, h, d, run)
        )
        cases[f"{h}-{a}-{d}"] = dict(
            ok=int(r["straight"]),
            status=r["status"],
            drive=float(r["drive_s"]),
            tilt=round(float(r["tilt_max_deg"]), 1),
            **pack(fn),
        )
    return cases


def build(main, repeat, filename):
    assert (
        len(main) == len(HEIGHTS) * len(SHIFTS) * len(DISTS)
        or filename != "report.html"
    )
    data = dict(main=series("main", main), repeat=series("repeat", repeat))
    assert len(data["main"]) == len(main) and len(data["repeat"]) == len(repeat)
    baseline = [
        r
        for r in read(V36 / "trials.csv")
        if f"{r['cm']}-{r['advance_cm']}-{r['start_cm']}" in data["main"]
    ]
    data["v36"] = series("v36", baseline)
    assert data["main"].keys() == data["v36"].keys()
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
