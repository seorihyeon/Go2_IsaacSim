"""Extract link-measured, hip-relative foot centres. Output y[k] is pre-command."""

import csv, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import protocol as plan
from foot_control import LEGS, gait

ROOT = Path(__file__).resolve().parent
RAW = ROOT / "raw"
SCENE = json.loads((RAW / "scene.json").read_text())
Y_NAMES = [f"{leg}_{a}_mm" for leg in LEGS for a in "xyz"] + ["roll_deg", "pitch_deg", "z_mm", "vx_mps"]
U_NAMES = ["delta_" + a for a in Y_NAMES[:12]]
PERIOD = 20
GROUPS = {
    "feet_mm": slice(0, 12),
    "front_mm": slice(0, 6),
    "rear_mm": slice(6, 12),
    "roll_deg": 12,
    "pitch_deg": 13,
    "height_mm": 14,
    "vx_mps": 15,
}


def write(name, rows):
    with (ROOT / name).open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def outputs(pose, vx):
    base = pose[:, 0]
    feet = pose[:, SCENE["feet"]]
    ball = feet[:, :, :3] + Rotation.from_quat(feet[:, :, 3:].reshape(-1, 4)).apply(
        [-0.002, 0, 0]
    ).reshape(-1, 4, 3)
    rot = Rotation.from_quat(base[:, 3:])
    local = np.einsum("nij,nkj->nki", rot.inv().as_matrix(), ball - base[:, None, :3]) - gait.HIP
    angles = rot.as_euler("xyz", degrees=True)
    y = np.column_stack(
        (local.reshape(len(pose), 12) * 1000, angles[:, :2], base[:, 2] * 1000, vx)
    )
    return y

def load(name):
    # First reported contact after physics reset refers to the previous step.
    # Only indices >=880 are exported. The first included output precedes input u[0].
    t0 = plan.WARM + plan.START
    ix = t0 + plan.INTERVAL * np.arange(plan.N + 1)
    with np.load(RAW / (name + ".npz")) as data:
        pose = data["pose"][ix].astype(float)
        y=outputs(pose,data["vel"][ix,0])
        base=pose[:,0]
        u = data["u"][ix[:-1]].reshape(plan.N, 12) * 1000
        normal = data["normal"][ix, :, 2]
        sl = slice(t0, ix[-1])
        torque_pct = 100 * data["saturated"][sl].mean()
        trace = data["pose"][sl, 0, :].astype(float)
        tilt = np.rad2deg(np.arccos(np.clip(1 - 2 * (trace[:, 3] ** 2 + trace[:, 4] ** 2), -1, 1)))
        info = dict(
            name=name,
            seed=int(data["seed"]),
            speed_mps=(base[-1, 0] - base[0, 0]) / 12,
            max_tilt_deg=tilt.max(),
            max_abs_y_mm=1000 * np.max(abs(trace[:, 1])),
            limited_pct=torque_pct,
            total_load_n=data["normal"][sl, :, 2].sum(1).mean(),
        )
    return u, y, normal, info


def export():
    runs = [load(name) for name in plan.TRIALS]
    us, ys, loads, info = zip(*runs)
    write("trials.csv", info)
    np.savez_compressed(
        ROOT / "signals.npz",
        names=plan.TRIALS,
        u=us,
        y=ys,
        normal_n=loads,
        input_channels=U_NAMES,
        output_channels=Y_NAMES,
        dt_s=0.02,
        phase_bin=np.arange(plan.N + 1) % PERIOD,
    )
    print("signals", np.shape(us), np.shape(ys))


if __name__ == "__main__":
    export()
