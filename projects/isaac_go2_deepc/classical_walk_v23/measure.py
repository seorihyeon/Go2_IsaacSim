"""Score measured link poses and contacts, independent of target foot trajectories."""

from pathlib import Path
import numpy as np
import csv, json

ROOT = Path(__file__).resolve().parent


def rotate(q, v):
    return v + 2 * np.cross(q[..., :3], np.cross(q[..., :3], v) + q[..., 3:] * v)


def measure(d, scene):
    t, dt = d["t"], scene["dt"]
    assert np.allclose(np.diff(t), dt)
    assert all(np.isfinite(d[k]).all() for k in d.files)
    idx = scene["feet"]
    pose = d["pose"]
    base = pose[:, 0]
    x, y, z, w = base[:, 3:].T
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))
    foot = pose[:, idx, :]
    p = foot[:, :, :3] + rotate(foot[:, :, 3:], np.array([-0.002, 0, 0])) - [0, 0, 0.022]
    origin = foot[:, :, :3] + rotate(foot[:, :, 3:], np.array(scene["com"]))
    vel = d["vel"][:, idx]
    v = vel[:, :, :3] + np.cross(vel[:, :, 3:], p - origin)
    normal = d["normal"][:, :, 2]
    contact = normal > 1.0
    slip = np.linalg.norm(v[:, :, :2], axis=-1) * contact
    start = round(1.6 / dt)
    a, b = start + round(0.8 / dt), start + round(5.6 / dt)
    stop = start + round(float(d["duration"]) / dt)
    assert len(t) == stop + round(1.6 / dt)
    assert np.allclose(t[[start, a, b, stop]], [0, 0.8, 5.6, 6.4])
    steady = slice(a, b)
    # Independent geometric cross-check using the USD foot link transforms.
    rel = rotate(base[:, None, 3:] * [-1, -1, -1, 1], p + [0, 0, 0.022] - base[:, None, :3])
    from gait import HIP, fk_jacobian

    fk = np.stack([fk_jacobian(q)[0] for q in d["q"]])
    fk_err = np.max(np.linalg.norm(fk + HIP - rel, axis=-1))
    # Check each of 12 periods for a real lift and support on every leg.
    swings = p[steady, :, 2].reshape(12, -1, 4).max(1) > 0.012
    loads = normal[steady].reshape(12, -1, 4).max(1) > 10
    cycles = int(np.sum(np.all(swings & loads, axis=1)))
    pair = contact[steady].astype(int)
    diagonal = (pair[:, 0] == pair[:, 3]) & (pair[:, 1] == pair[:, 2]) & (pair[:, 0] != pair[:, 1])
    drift = np.max(np.linalg.norm(base[-100:, :2] - base[-1, :2], axis=1))
    distance = base[-1, 0] - base[start, 0]
    forward = (base[b, 0] - base[a, 0]) / (t[b] - t[a])
    lateral = np.max(np.abs(base[start:, 1] - base[start, 1]))
    success = (
        cycles == 12
        and tilt.max() < 12
        and lateral < 0.10
        and forward > 0.75 * d["speed"]
        and abs(forward - d["speed"]) <= 0.05
        and drift < 0.02
        and contact[-100:].mean() > 0.95
    )
    score = dict(
        speed=float(d["speed"]),
        phase=float(d["phase"]),
        pass_walk=int(success),
        forward_mps=forward,
        travel_m=distance,
        max_side_cm=lateral * 100,
        max_tilt_deg=tilt.max(),
        stop_drift_mm=drift * 1000,
        lift_load_cycles=cycles,
        diagonal_pct=diagonal.mean() * 100,
        peak_gap_mm=p[steady, :, 2].max() * 1000,
        slip_mm_per_leg_cycle=slip[steady].sum() * dt * 1000 / 48,
        load_N=normal[steady].sum(axis=1).mean(),
        max_torque_Nm=np.abs(d["tau"]).max(),
        clip_pct=d["saturated"].mean() * 100,
        fk_max_mm=fk_err * 1000,
    )
    return score, p, normal, tilt, slip


def analyze(folder="raw"):
    directory = ROOT / folder
    scene = json.loads((directory / "scene.json").read_text())
    rows = []
    for name in sorted(directory.glob("*.npz")):
        with np.load(name) as d:
            score, _, _, _, _ = measure(d, scene)
            rows.append(score)
            print(name.stem, " ".join(f"{x:.4f}" for x in list(score.values())[2:]))
    if rows:
        with (directory / "summary.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
    return rows


if __name__ == "__main__":
    import sys

    analyze(*sys.argv[1:])
