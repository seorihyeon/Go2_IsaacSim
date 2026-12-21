"""Portable side-view replay. Never interpolate physics for scoring."""

from audit import previous_path, ROOT, path, score, plan, SHIFTS

HEIGHTS = range(10, 17)
import json, csv, base64
import numpy as np


def pack(p):
    root, ball, stop, head = score.load(p)
    with np.load(p) as z:
        idx = np.arange(399, len(root) - 1, 8)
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
        cmd = np.zeros((len(idx), 2))
        if "load_plan" in z:
            cmd = z["load_plan"][idx + 1, 3:5] * [1000.0, 10.0]
        fz = z["normal"][idx + 1, :, 2]
        fx = abs(z["step_force"][idx + 1, 2:, 0])
        tilt = np.degrees(
            2 * np.arcsin(np.minimum(1, np.linalg.norm(root[idx, 3:5], axis=1)))
        )
        frame = np.column_stack((pos, cmd, fz, fx, tilt * 10, np.zeros(len(idx))))
        assert frame.shape[1] == 46 and abs(frame).max() < 32767
        return base64.b64encode(np.rint(frame).astype("<i2").tobytes()).decode("ascii")


def read(name):
    with (ROOT / name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def series(run):
    rows = read("trials.csv" if run == "main" else run + ".csv")
    cases = {}
    for r in rows:
        a, h, d = map(int, (r["advance_cm"], r["cm"], r["start_cm"]))
        cases[f"{h}-{a}-{d}"] = dict(
            ok=int(r["straight"]),
            status=r["status"],
            tilt=round(float(r["tilt_max_deg"]), 1),
            frames=pack(path(a, h, d, run)),
            events=[],
        )
        if run not in ("main", "extension"):
            continue
        old = previous_path(path(a, h, d, run))
        prev = score.score(old)
        cases[f"{h}-{a}-{d}"]["fixed"] = dict(
            ok=prev["straight"],
            status=prev["status"],
            tilt=round(float(prev["tilt_max_deg"]), 1),
            frames=pack(old),
        )
    cache = {}
    for e in read("swings.csv" if run == "main" else run + "_swings.csv"):
        key = "-".join([e["cm"], e["advance_cm"], e["start_cm"]])
        h, a, d = map(int, key.split("-"))
        k = round(float(e["lift_s"]) * 200) + 400
        j = ("FL", "FR", "RL", "RR").index(e["leg"])
        if not (-24 < float(e["lift_x_cm"]) < 1 and float(e["target_x_cm"]) > -10):
            continue
        graphs = []
        p = path(a, h, d, run)
        for trace in (
            previous_path(p) if run in ("main", "extension") else path(a, h, d),
            p,
        ):
            if trace not in cache:
                cache[trace] = score.load(trace)[1]
            foot = cache[trace][k - 1 : k + 30, j][:, [0, 2]].copy()
            foot[:, 1] -= 0.022
            graphs.append(np.round(foot * 100, 3).tolist())
        cases[key]["events"].append(
            dict(
                graphs=graphs,
                n=int(e["safe"]),
                gap=None if not e["edge_gap_cm"] else float(e["edge_gap_cm"]),
                leg=("왼앞", "오른앞", "왼뒤", "오른뒤")[j],
                t=float(e["lift_s"]),
                a=float(e["apex"]),
                x=float(e["target_x_cm"]),
            )
        )
    return cases


def build():
    cases = series("main")
    cases.update(series("extension"))
    for run in ("repeat", "boundary"):
        if (ROOT / (run + ".csv")).exists():
            for key, repeated in series(run).items():
                cases[key]["repeat"] = repeated
    assert len(cases) == len(SHIFTS) * len(HEIGHTS) * len(plan.DISTS)
    data = dict(
        cases=cases, heights=list(HEIGHTS), shifts=list(SHIFTS), dist=list(plan.DISTS)
    )
    source = (ROOT / "template.html").read_text(encoding="utf-8")
    (ROOT / "report.html").write_text(
        source.replace("@DATA@", json.dumps(data, separators=(",", ":"))),
        encoding="utf-8",
    )


if __name__ == "__main__":
    build()
