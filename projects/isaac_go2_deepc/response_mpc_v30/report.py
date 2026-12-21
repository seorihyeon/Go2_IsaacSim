"""Encode measured Go2 link and foot positions at 25 Hz for offline 3D comparison."""

import json, csv, base64
import numpy as np
from bench import score
from plan import ROOT, DISTS, MODES, HEIGHTS, trial_path


def load(name):
    with (ROOT / name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def pack(path, meta):
    b, feet, stop, head = score.load(path)
    with np.load(path) as z:
        t = np.arange(399, len(b) - 1, 8)
        # End at last full replay frame. Pose k is measured just before issuing command k+1.
        pose = z["links"][t].astype(float)
        positions = np.concatenate(
            [pose[:, meta["joints"], :3], feet[t], head[t, None, :], b[t, None, :3]], axis=1
        )
        positions[:, :, 1] -= 4 * meta["h"]
        xyz = np.round(positions.reshape(len(t), -1) * 1000)
        force = z["normal"][t[:, None] + np.arange(-2, 2), :, 2].mean(1)
        u = z["u"][t + 1]
        tilt = np.rad2deg(2 * np.arcsin(np.minimum(1.0, np.linalg.norm(b[t, 3:5], axis=1))))
        values = np.column_stack([xyz, force * 10, u * 1000, tilt * 100])
        assert values.shape[1] == 71 and np.abs(values).max() < 32767
        return base64.b64encode(np.round(values).astype("<i2").tobytes()).decode()


def build():
    names = json.loads((ROOT / "classic_scene.json").read_text())["links"]
    joints = [
        names.index("/World/Go2/" + leg + "_" + part)
        for part in ("hip", "thigh", "calf")
        for leg in ("FL", "FR", "RL", "RR")
    ]
    data = {}
    lookup = {(r["mode"], int(r["cm"]), int(r["start_cm"])): r for r in load("trials.csv")}
    for h in sorted(HEIGHTS):
        for d in DISTS:
            case = []
            for m in MODES:
                r = lookup[m, h, d]
                case.append(
                    dict(
                        status=r["status"],
                        ok=int(r["straight"]),
                        tilt=round(float(r["tilt_max_deg"]), 2),
                        side=round(float(r["y_max_cm"]), 2),
                        margin=round(float(r["foot_clearance_cm"]), 2),
                        time=round(float(r["drive_s"]), 3),
                        first=r["first_command_s"],
                        active=int(r["active_blocks"]),
                        frames=pack(trial_path(m, h, d), dict(joints=joints, h=h)),
                    )
                )
            data[f"{h}_{d}"] = case
    template = (ROOT / "template.html").read_text(encoding="utf8")
    obj = dict(
        trials=data,
        repeat=load("repeat.csv"),
        scores=[r for r in load("model_check.csv") if r["group"] == "steps"],
    )
    (ROOT / "report.html").write_text(
        template.replace("@APP@", (ROOT / "viewer.js").read_text(encoding="utf8")).replace(
            "@DATA@", json.dumps(obj, separators=(",", ":"))
        ),
        encoding="utf8",
    )


if __name__ == "__main__":
    build()
