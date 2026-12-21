"""Common 50 Hz measurement pipeline for model fitting, replay and simulation."""

import sys
from collections import deque
import numpy as np
from experiment import V27, START, DTICKS, LIMIT

sys.path.append(str(V27))
from foot_control import gait

PERIOD = 20
ORDER = 4
HORIZON = 5
SUPPORT_N = 5.0
NY = 16
# mm, deg, mm, m/s, then support indicators, normal loads in N, fore-aft
# components of normals in N, vertical speed and two angular velocities.
UNITS = np.r_[
    np.tile([10, 10, 10], 4), 4, 5, 18, 0.15, np.ones(4), np.full(4, 45), np.full(4, 30), 0.25, 1.0, 1.0
]


class Observer:
    def __init__(self):
        self.height = None
        self.spread = 0.0

    def measure(self, quat, vel, q, normal):
        """Quaternion XYZW, world velocity, joint matrix and mean of last four contact samples."""
        foot = gait.fk_jacobian(np.asarray(q, dtype=float))[0]
        roll, pitch, _ = gait.rpy(np.asarray(quat, dtype=float))
        nz = np.maximum(0.0, normal[:, 2])
        support = nz >= SUPPORT_N
        self.spread = 0.0
        if support.any():
            up = np.array([-np.sin(pitch), np.cos(pitch) * np.sin(roll), np.cos(pitch) * np.cos(roll)])
            dist = gait.RADIUS - (foot + gait.HIP) @ up
            self.spread = float(np.ptp(dist[support]))
            self.height = np.average(dist[support], weights=nz[support])
        else:
            if self.height is None:
                self.height = gait.HEIGHT
            else:
                self.height += DTICKS * gait.DT * vel[2]
        y = np.r_[
            foot.ravel() * 1000,
            np.degrees([roll, pitch]),
            1000 * self.height,
            vel[0],
            support,
            nz,
            normal[:, 0],
            vel[2:5],
        ]
        if not np.isfinite(y).all():
            raise ValueError("Non-finite measurement")
        return y


def history(y, u, phase, mean):
    """Row(s) for y[k-3:k+1], u[k-3:k], phase of y[k]."""
    idx = (np.asarray(phase)[..., None] + np.arange(1 - ORDER, 1)) % PERIOD
    a = (np.asarray(y) - mean[idx]) / UNITS
    b = np.asarray(u) / LIMIT
    return np.concatenate([a.reshape(*a.shape[:-2], -1), b.reshape(*b.shape[:-2], -1)], axis=-1)


class Memory:
    def __init__(self):
        self.sensor = Observer()
        self.y = deque(maxlen=ORDER)
        self.u = deque(maxlen=ORDER - 1)

    def observe(self, j, quat, vel, q, forces):
        self.y.append(self.sensor.measure(quat, vel, q, forces))
        return (j + (START - 400) // DTICKS) % PERIOD  # first controller update t=1.0 s
