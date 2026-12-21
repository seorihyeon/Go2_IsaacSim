"""Flat-ground diagonal trot. SI, +X forward, +Y left. Four rows FL FR RL RR."""

import numpy as np

LEGS = ("FL", "FR", "RL", "RR")
SIDE = np.array([1.0, -1.0, 1.0, -1.0])
HIP = np.column_stack(([0.1934, 0.1934, -0.1934, -0.1934], 0.0465 * SIDE, np.zeros(4)))
OFFSET = 0.0955 * SIDE
L = 0.213
RADIUS = 0.022
TOE_X = -0.002  # foot collision sphere centre relative to the foot frame
LOWER = np.hypot(L, TOE_X)
ALPHA = np.arctan2(-TOE_X, L)
HEIGHT = 0.320
NEUTRAL = np.column_stack((np.full(4, 0.0), 0.116 * SIDE, np.full(4, RADIUS - HEIGHT)))
DT = 0.005
PERIOD = 0.40
DUTY = 0.62
LIFT = 0.041
PHASE = np.array([0.0, 0.5, 0.5, 0.0])


def ik(p):
    """Feet relative to hip pivots in body axes. Flexed knee solution only."""
    x, y, z = p.T
    h2 = y * y + z * z - OFFSET**2
    cos_k = (h2 + x * x - L * L - LOWER**2) / (2 * L * LOWER)
    if np.any(h2 <= 0) or np.any(abs(cos_k) >= 1):
        raise ValueError("Foot target outside leg workspace")
    h = np.sqrt(h2)
    hip = np.arctan2(y, -z) - np.arctan2(OFFSET, h)
    knee = -np.arccos(cos_k)
    thigh = np.arctan2(-x, h) - np.arctan2(LOWER * np.sin(knee), L + LOWER * cos_k)
    return np.column_stack((hip, thigh, knee - ALPHA))


def fk_jacobian(q):
    a, b, c = q.T
    u = b + c + ALPHA
    ca, sa = np.cos(a), np.sin(a)
    x2, h2 = -LOWER * np.sin(u), LOWER * np.cos(u)
    x, h = x2 - L * np.sin(b), h2 + L * np.cos(b)
    y, z = OFFSET * ca + h * sa, OFFSET * sa - h * ca
    p = np.column_stack((x, y, z))
    J = np.empty((4, 3, 3))
    J[:, :, 0] = np.column_stack((np.zeros(4), -z, y))
    J[:, :, 1] = np.column_stack((-h, x * sa, -x * ca))
    J[:, :, 2] = np.column_stack((-h2, x2 * sa, -x2 * ca))
    return p, J


def smooth(u):
    t = np.clip(u, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def trajectory(elapsed, speed, duration, offset):
    # Start/end with all feet planted. Fade both stride and load transfer.
    gain = smooth(min(elapsed, duration - elapsed) / 0.8)
    phase = (PHASE + offset + elapsed / PERIOD) % 1.0
    s = np.clip((phase - DUTY) / (1 - DUTY), 0.0, 1.0)
    foot = NEUTRAL.copy()
    # Foot velocity at both swing boundaries equals -v in the body frame.
    stride = gain * PERIOD * (0.5 * DUTY - phase + smooth(s))
    foot[:, 0] += speed * stride
    foot[:, 2] += LIFT * gain * np.sin(np.pi * s) ** 2
    ramp = (DUTY - 0.5) / 2.0
    support = smooth(np.minimum(phase, DUTY - phase) / ramp)
    load = smooth(min(elapsed, duration - elapsed) / 0.32)
    return foot, (1.0 - load) + load * support, speed * gain, stride, gain


def rpy(quat):
    x, y, z, w = quat
    return np.array(
        [
            np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
            np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
        ]
    )


class Trot:
    def __init__(self, mass):
        self.mass = mass
        self.last = ik(NEUTRAL)
        self.trim = 0.0

    def step(self, elapsed, speed, duration, offset, base, vel, q, qd):
        target, weights, cmd, stride, gain = trajectory(elapsed, speed, duration, offset)
        roll, pitch, yaw = rpy(base[3:])
        # Integral trim of forward speed. Stride goes to zero when stopping.
        self.trim = np.clip(self.trim + 1.6 * DT * gain * (cmd - vel[0]), -0.09, 0.12)
        target[:, 0] += stride * self.trim
        # Track the straight line y=0. Cancel horizontal shifts due to trunk lean.
        target[:, 1] += stride * np.clip(-1.25 * base[1] - cmd * yaw, -0.12, 0.12)
        target[:, 1] -= 0.28 * np.clip(roll, -0.16, 0.16)
        target[:, 0] += 0.28 * np.clip(pitch, -0.18, 0.18)
        ref = ik(target)
        refdot = (ref - self.last) / DT
        self.last = ref
        feet, J = fk_jacobian(q)
        r = feet + HIP
        # Virtual spring/damper on the trunk, using flat-ground small-angle feedback.
        vx, vy, vz, wx, wy, wz = vel
        total = self.mass * 9.81 + 700 * (HEIGHT - base[2]) - 48 * vz
        mix = weights / weights.sum()
        fz = mix * (
            total
            + (-85 * roll - 6 * wx) * r[:, 1] / 0.16**2
            - (-85 * pitch - 6 * wy) * r[:, 0] / 0.20**2
        )
        fz = np.clip(fz, 0.0, 125.0)
        fx = 50 * (cmd - vx)
        fy = -70 * vy - 80 * base[1]
        mz = -18 * yaw - 2.5 * wz
        force = np.stack(
            [mix * (fx - mz * r[:, 1] / 0.065), mix * (fy + mz * r[:, 0] / 0.065), fz], axis=1
        )
        # Torque exerted by each leg on the ground opposes desired reaction.
        feed = -np.einsum("lij,li->lj", J, force)
        torque = feed + 56 * (ref - q) + 1.05 * (refdot - qd)
        cap = np.where(qd * torque > 0, 20.2, 23.4) * np.clip((30 - abs(qd)) / 16.5, 0, 1)
        return dict(
            tau=np.clip(torque, -cap, cap),
            ref=ref,
            target=target,
            weights=weights,
            command=cmd,
            saturated=(abs(torque) > cap),
        )
