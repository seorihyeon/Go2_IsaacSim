"""Translate the single-step end criteria to the final plateau and check every nosing."""

from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parents[2] / "work" / "go2_unitree_v22"))
import score as reference

load, write = reference.load, reference.write
meta, radii = reference.meta, reference.radii


def score(p):
    dr, h, v, d, a = p.stem.split("_")
    h, v, d, a = map(int, [h, v, d, a])
    with np.load(p) as raw:
        edges = raw["edges"]
    edge = edges[-1]
    start, end = 0.0, len(edges) * h / 100
    b, f, stop, head = load(p)
    dt = meta["dt"]
    n = round(2 / dt)
    last = slice(-round(0.5 / dt), None)
    assert len(b) - stop == round(1.5 / dt)
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (b[:, 3] ** 2 + b[:, 4] ** 2), -1, 1)))
    foot = f[:, :, 0] - edge - radii
    gap = f[:, :, 2] - end - radii
    near = np.abs(gap[last]).min(axis=0).max()
    drift = np.linalg.norm(b[last, :2] - b[-1, :2], axis=1).max()
    margin = foot[last].min()
    peak = tilt[n:].max()
    assert (
        0.15 < b[n - 1, 2] - start < 0.4
        and tilt[n - 1] < 10
        and (f[n - 1, :, 0] < 0).all()
    )
    status = "pass"
    if peak >= 60:
        status = "tip"
    elif abs(f[n:, :, 1] - h * 4).max() >= 1.85:
        status = "lateral"
    elif margin <= 0:
        status = "blocked"
    elif (
        tilt[last].max() > 10
        or abs(b[last, 2] - end - (b[n - 1, 2] - start)).max() > 0.055
        or drift > 0.05
        or near > 0.015
    ):
        status = "unstable"
    hdist = np.maximum(0.0, edges - head[n:, 0, None])
    vdist = np.maximum(0.0, head[n:, 2, None] - np.arange(1, len(edges) + 1) * h * 0.01)
    head_gap = min(head[n:, 2].min(), np.hypot(hdist, vdist).min()) - 0.047
    speed = (b[n + round(0.4 / dt) - 1, 0] - b[n - 1, 0]) / 0.4
    yaw = np.abs(
        np.degrees(
            np.arctan2(
                2 * (b[:, 6] * b[:, 5] + b[:, 3] * b[:, 4]),
                1 - 2 * (b[:, 4] ** 2 + b[:, 5] ** 2),
            )
        )
    )
    lateral = abs(b[n:, 1] - h * 4).max()
    line_ok = int(status == "pass" and lateral <= 0.25 and head_gap > 0.001)
    return dict(
        z_settle_cm=100 * (b[n - 1, 2] - start),
        id=p.stem,
        direction=dr,
        cm=h,
        v_cmd=v / 100,
        start_cm=d,
        yaw_deg=a,
        status=status,
        tilt_max_deg=peak,
        tilt_stop_deg=tilt[last].max(),
        foot_clearance_cm=margin * 100,
        foot_gap_mm=near * 1000,
        drift_cm=drift * 100,
        body_x_cm=(b[-1, 0] - edge) * 100,
        z_final_cm=(b[-1, 2] - end) * 100,
        first_400ms_mps=speed,
        straight=line_ok,
        head_gap_mm=head_gap * 1000,
        yaw_peak_deg=yaw[n:].max(),
        drive_s=(stop - n) * dt,
        y_max_cm=abs(b[n:, 1] - h * 4).max() * 100,
    )
