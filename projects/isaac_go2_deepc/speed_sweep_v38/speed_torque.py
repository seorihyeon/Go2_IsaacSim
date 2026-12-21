"""Independent vector replay of the 200 Hz torque calculation after settling."""

import numpy as np


def check_torque(raw, root, stop, h, mass, velocity_cm_s):
    # k is the command tick. Root k-1, q[k] and qd[k] are pre-step observations.
    k = np.arange(400, len(root))
    pos = root[k - 1, :3].copy()
    pos[:, 1] -= 4 * h
    x, y, z, w = root[k - 1, 3:].T
    pose = raw["pose_ref"][400:]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) - pose[:, 1]
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)) - pose[:, 2]
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    vx, vy, vz, wx, wy, wz = raw["vel"][400:].T.astype(float)

    def smooth(s):
        s = np.clip(s, 0.0, 1.0)
        return s * s * (3.0 - 2.0 * s)

    t = (k - 400) * 0.005
    phase = (t[:, None] / 0.4 + np.array([0.0, 0.5, 0.5, 0.0])) % 1.0
    ramp = smooth(np.minimum(phase, 0.62 - phase) / 0.06)
    load = smooth(np.where(k < stop, t, 0.0) / 0.32)
    weights = 1.0 + load[:, None] * (ramp - 1.0)
    mix = weights / weights.sum(axis=1, keepdims=True)
    assert np.allclose(
        raw["command"][400:],
        (velocity_cm_s / 100.0) * smooth(np.where(k < stop, t, 0.0) / 0.8),
    )
    q = raw["q"][400:].astype(float)
    qd = raw["qd"][400:].astype(float)
    hip, thigh, calf = np.moveaxis(q, 2, 0)
    c, s = np.cos(hip), np.sin(hip)
    phi = thigh + calf + np.arctan2(0.002, 0.213)
    toe = np.hypot(0.213, 0.002)
    shank_x, shank_h = -toe * np.sin(phi), toe * np.cos(phi)
    longitudinal = shank_x - 0.213 * np.sin(thigh)
    distance = shank_h + 0.213 * np.cos(thigh)
    offset = np.array([0.0955, -0.0955, 0.0955, -0.0955])
    lateral = c * offset + s * distance
    vertical = s * offset - c * distance
    rx = longitudinal + [0.1934, 0.1934, -0.1934, -0.1934]
    ry = lateral + [0.0465, -0.0465, 0.0465, -0.0465]
    mg = mass * 9.81 + 700 * (0.32 + pose[:, 0] - pos[:, 2]) - 48 * vz
    roll_m = -85 * roll - 6 * wx
    pitch_m = -85 * pitch - 6 * wy
    base_fz = np.clip(
        mix
        * (mg[:, None] + roll_m[:, None] * ry / 0.0256 - pitch_m[:, None] * rx / 0.04),
        0.0,
        125.0,
    )
    ctrl = raw["load_plan"][400:]
    delta = mix * (700 * ctrl[:, 3, None] + ctrl[:, 4, None] * [-2, -2, 2, 2])
    fz = base_fz + delta
    err = np.max(abs(fz - ctrl[:, 9:]))
    assert err < 0.002, err
    mz = -18 * yaw - 2.5 * wz
    fx = mix * (50 * (raw["command"][400:] - vx)[:, None] - mz[:, None] * ry / 0.065)
    fy = mix * ((-70 * vy - 80 * pos[:, 1])[:, None] + mz[:, None] * rx / 0.065)
    hip_tau = vertical * fy - lateral * fz
    transverse = c * fz - s * fy
    thigh_tau = distance * fx + longitudinal * transverse
    calf_tau = shank_h * fx + shank_x * transverse
    ref = raw["ref"][399:].astype(float)
    unbounded = (
        np.stack([hip_tau, thigh_tau, calf_tau], axis=2)
        + 56 * (ref[1:] - q)
        + 1.05 * (np.diff(ref, axis=0) / 0.005 - qd)
    )
    cap = np.where(qd * unbounded > 0, 20.2, 23.4) * np.clip(
        (30 - abs(qd)) / 16.5, 0.0, 1.0
    )
    torque_err = np.max(abs(raw["tau"][400:] - np.clip(unbounded, -cap, cap)))
    assert torque_err < 0.002, torque_err
    return err, torque_err
