"""Build a portable comparison and replay using only the measured trajectories."""

import sys, json, base64, gzip, importlib.util
import numpy as np
from evaluate import ROOT, V23, SOURCES, build, frontier

sys.path.append(str(V23))
module = importlib.util.spec_from_file_location("old3d", V23 / "report.py")
old = importlib.util.module_from_spec(module)
module.loader.exec_module(old)


def scene_code():
    # Use v23's renderer without changing its report or controller.
    template = (V23 / "replay_template.html").read_text(encoding="utf-8-sig")
    decode = template[template.index("function decode") : template.index("data.forEach")]
    renderer = template[template.index("const gl=") : template.index("</script>")]
    start = renderer.index(" const [g,w,h]=")
    end = renderer.index(" if(!gl){", start)
    renderer = renderer[:start] + " ground(p);const w=cx*2,h=cy*2;\n" + renderer[end:]
    return decode + renderer.replace("z-.195", "z-centerZ").replace(
        "p[k+1],p[k+2]", "p[k+1]-centerY,p[k+2]"
    )


def pack(r):
    # Positions relative to the edge and lane, 0.1 mm precision. 25 Hz + last sample.
    path = SOURCES[r["model"]] / "raw" / (r["id"] + ".npz")
    with np.load(path) as data:
        stop = int(data["stop"])
        frames = data["links"]
    b = frames[:, 0].astype(float)
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (b[:, 3] ** 2 + b[:, 4] ** 2), -1, 1)))
    k = np.arange(399, len(frames), 8)
    if k[-1] != len(frames) - 1:
        k = np.append(k, len(frames) - 1)
    pose = frames[k].astype(float)
    pose[:, :, :3] -= [6.0 if r["direction"] == "down" else 0.0, 4 * r["cm"], 0.0]
    pose[:, :, :3] *= 10000
    pose[:, :, 3:] *= 30000
    assert abs(pose).max() < 32767, (path, abs(pose).max())
    q = np.rint(pose).astype("<i2")
    delta = np.diff(q, axis=0, prepend=np.zeros_like(q[:1]))
    body = {
        "model": r["model"],
        "dr": r["direction"],
        "cm": r["cm"],
        "d": r["start_cm"],
        "before": round(float(tilt[400:stop].max()), 3),
        "after": round(float(tilt[stop:].max()), 3),
        "status": r["status"],
        "extra": r["straight"],
        "head": round(float(r["head_gap_mm"]), 2),
        "tilt": round(float(r["tilt_max_deg"]), 2),
        "side": round(float(r["y_max_cm"]), 2),
        "actual": round(float(r["start_settled_cm"]), 2),
        "speed": r["approach_mps"],
        "stop": stop - 400,
        "end": len(frames) - 400,
        "id": r["id"],
        "blob": base64.b64encode(gzip.compress(delta.tobytes(), compresslevel=3, mtime=0)).decode(
            "ascii"
        ),
    }
    return body


def main(partial):
    rows, summary = build(partial)
    packed = [pack(r) for r in rows]
    values = [frontier(summary, "classic", dr, s) for dr in ("up", "down") for s in ("passed", "strict")]
    source = (ROOT / "template.html").read_text(encoding="utf-8-sig")
    html = (
        source.replace("/*SCENE*/", scene_code())
        .replace("/*DATA*/", json.dumps(packed, separators=(",", ":")))
        .replace("/*MESH*/", json.dumps(old.surfaces()))
        .replace("/*VALUES*/", json.dumps(values))
    )
    (ROOT / ("preview.html" if partial else "report.html")).write_text(html, encoding="utf-8")
    print(len(packed), "rows", len(html), "chars")


if __name__ == "__main__":
    main("--partial" in sys.argv)
