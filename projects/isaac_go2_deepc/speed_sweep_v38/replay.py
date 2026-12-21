"""Build a self-contained record viewer with one 25 Hz series per trial."""

import base64, json
import numpy as np
from verify_speed import ROOT, read, judge, key, path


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
        x, y, zz, w = root[idx, 3:7].T
        actual = -np.degrees(np.arcsin(np.clip(2 * (w * y - zz * x), -1, 1)))
        desired = -np.degrees(z["pose_ref"][idx + 1, 2])
        frame = np.column_stack(
            (
                pos,
                fz,
                level,
                tilt * 10,
                idx - 399,
                actual * 10,
                desired * 10,
                z["vel"][idx + 1, 0] * 1000,
                z["command"][idx + 1] * 1000,
            )
        )
        assert (
            frame.shape[1] == 50
            and np.isfinite(frame).all()
            and abs(frame).max() < 32767
        )
        packed = base64.b64encode(np.rint(frame).astype("<i2").tobytes()).decode(
            "ascii"
        )
        near = np.flatnonzero(root[idx, 0] >= -0.30)
        return packed, int(near[0] if len(near) else np.argmax(root[idx, 0]))


def build(main, repeat, filename):
    if filename == "report.html":
        assert len(main) == 2450
    target = ROOT / filename
    template = (ROOT / "template.html").read_text(encoding="utf-8")
    first, last = template.split("__DATA__")
    with target.open("w", encoding="utf-8") as out:
        out.write(first)
        out.write("{")
        for run, rows in [("main", main), ("repeat", repeat)]:
            if run == "repeat":
                out.write(",")
            out.write('"' + run + '":{')
            seen = set()
            for i, r in enumerate(rows):
                v, h, a, d = key(r)
                name = f"{v}-{h}-{a}-{d}"
                assert name not in seen
                seen.add(name)
                frames, near = pack(path(v, h, a, d, run))
                data = dict(
                    ok=int(r["straight"]),
                    status=r["status"],
                    drive=float(r["drive_s"]),
                    tilt=round(float(r["tilt_max_deg"]), 1),
                    entry=near,
                    frames=frames,
                    reason=r["reason"],
                )
                if i:
                    out.write(",")
                out.write('"' + name + '":' + json.dumps(data, separators=(",", ":")))
            out.write("}")
        out.write("}")
        out.write(last)
    print(target.name, target.stat().st_size, flush=True)


if __name__ == "__main__":
    build(
        read("main.csv") + read("old.csv"),
        read("repeat.csv") if (ROOT / "repeat.csv").is_file() else [],
        "report.html",
    )
