"""Pack a self-contained 3-D replay of measured USD link poses, no solver in browser."""

import json, base64
import numpy as np
from measure import ROOT, measure, analyze


def encode(a, dtype):
    return base64.b64encode(a.astype(dtype).tobytes()).decode("ascii")


def surfaces():
    items = []
    with np.load(ROOT / "visuals.npz") as m:
        for key in m:
            if key[0] != "p":
                continue
            link = int(key[1:].split("_")[0])
            p = m[key].astype(float)
            tri = m["i" + key[1:]]
            # Cluster close vertices in link coordinates, for display only.
            _, ii = np.unique(np.rint(p / 0.0018).astype(int), axis=0, return_inverse=True)
            ii = ii.reshape(-1)
            vertices = (
                np.stack([np.bincount(ii, weights=axis) for axis in p.T], axis=1)
                / np.bincount(ii)[:, None]
            )
            tri = ii[tri]
            tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])]
            assert len(vertices) < 65536
            items.append([link, encode(np.rint(vertices * 60000), "<i2"), encode(tri, "<u2")])
    return items


def build():
    rows = analyze()
    assert len(rows) == 9
    data = []
    scene = json.loads((ROOT / "raw/scene.json").read_text())
    for file, row in zip(sorted((ROOT / "raw").glob("*.npz")), rows):
        with np.load(file) as d:
            _, p, normal, tilt, slip = measure(d, scene)
            # 50 Hz playback. Scores and force histories remain sampled at 200 Hz.
            poses = d["pose"][::4]
            sample = np.column_stack(
                (
                    d["t"],
                    d["pose"][:, 0, 0] - d["pose"][320, 0, 0],
                    d["command"],
                    d["vel"][:, 0, 0],
                    tilt,
                    normal,
                    p[:, :, 2] * 1000,
                )
            )
            data.append(
                dict(
                    stats={k: round(float(v), 6) for k, v in row.items()},
                    links=encode(poses, "<f4"),
                    statsSeries=encode(sample, "<f4"),
                )
            )
    body = (ROOT / "replay_template.html").read_text(encoding="utf-8-sig")
    (ROOT / "report.html").write_text(
        body.replace("/*DATA*/", json.dumps(data)).replace("/*MESH*/", json.dumps(surfaces())),
        encoding="utf-8",
    )


if __name__ == "__main__":
    build()
