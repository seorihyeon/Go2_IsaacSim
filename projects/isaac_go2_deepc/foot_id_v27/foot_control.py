"""Go2 simulated foot command input. Metres, hip-relative ball centres in body axes (+X forward, +Y left, +Z up)."""

import sys
from collections.abc import Mapping
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
V23 = HERE.parent / "classical_walk_v23"
V26 = HERE.parent / "classical_swing_v26"
sys.path.insert(0, str(V23))
import gait

sys.path.pop(0)
assert Path(gait.__file__).resolve() == V23 / "gait.py"
LEGS = gait.LEGS


def box40(elapsed, speed, duration, offset):
    """Frozen equivalent of v26 box40, without modifying process-wide gait settings."""
    foot, weights, cmd, stride, gain = gait.trajectory(elapsed, speed, duration, offset)
    phase = (gait.PHASE + offset + elapsed / gait.PERIOD) % 1.0
    s = np.clip((phase - gait.DUTY) / (1 - gait.DUTY), 0.0, 1.0)
    u = np.minimum(1.0, np.minimum(s, 1.0 - s) / 0.3)
    foot[:, 2] = gait.NEUTRAL[:, 2] + 0.12 * gain * np.sin(np.pi * 0.5 * u) ** 2
    foot[:, 0] += speed * gain * gait.PERIOD * (gait.smooth((s - 0.3) / 0.4) - gait.smooth(s))
    return foot, weights, cmd, stride, gain


def resolve(nominal, *, targets=None, offsets=None):
    """Accept either a leg-to-xyz mapping or all four rows. No broadcasting or persistent override."""
    if targets is not None and offsets is not None:
        raise ValueError("Choose absolute targets OR additive offsets")
    action = targets if targets is not None else offsets
    out = np.array(nominal, dtype=float, copy=True)
    if out.shape != (4, 3) or not np.isfinite(out).all():
        raise ValueError("Expected finite nominal feet (4, 3)")
    if action is None:
        return out
    if isinstance(action, Mapping):
        unknown = set(action) - set(LEGS)
        if unknown:
            raise ValueError(f"Unknown legs: {unknown}")
        if not action:
            return out
        idx = [LEGS.index(leg) for leg in action]
        values = np.asarray(list(action.values()), dtype=float)
    else:
        idx = list(range(4))
        values = np.asarray(action, dtype=float)
    if values.shape != (len(idx), 3) or not np.isfinite(values).all():
        raise ValueError("Expected one finite xyz vector per selected leg")
    out[idx] = values if targets is not None else out[idx] + values
    return out


class FootTrot(gait.Trot):
    """200 Hz box40 controller. Explicit lower/upper joint limit matrices in leg order."""

    def __init__(self, mass, lo, hi):
        super().__init__(mass)
        self.lo, self.hi = (np.array(a, dtype=float, copy=True) for a in (lo, hi))
        if any(a.shape != (4, 3) or not np.isfinite(a).all() for a in (self.lo, self.hi)) or np.any(
            self.lo >= self.hi
        ):
            raise ValueError("Invalid joint limits")

    def _plan(self, elapsed, speed, duration, offset, base, vel):
        target, weights, cmd, stride, gain = box40(elapsed, speed, duration, offset)
        roll, pitch, yaw = gait.rpy(base[3:])
        trim = np.clip(self.trim + 1.6 * gait.DT * gain * (cmd - vel[0]), -0.09, 0.12)
        target[:, 0] += stride * trim
        target[:, 1] += stride * np.clip(-1.25 * base[1] - cmd * yaw, -0.12, 0.12)
        target[:, 1] -= 0.28 * np.clip(roll, -0.16, 0.16)
        target[:, 0] += 0.28 * np.clip(pitch, -0.18, 0.18)
        return target, weights, cmd, trim, roll, pitch, yaw

    def nominal(self, elapsed, speed, duration, offset, base, vel):
        """Calculate the unmodified command for this tick without advancing memory."""
        return self._plan(elapsed, speed, duration, offset, base, vel)[0]

    def step(self, elapsed, speed, duration, offset, base, vel, q, qd, *, targets=None, offsets=None):
        nominal, weights, cmd, trim, roll, pitch, yaw = self._plan(
            elapsed, speed, duration, offset, base, vel
        )
        target = resolve(nominal, targets=targets, offsets=offsets)
        ref = gait.ik(target)
        if not np.isfinite(ref).all() or np.any((ref < self.lo) | (ref > self.hi)):
            raise ValueError("IK target exceeds joint limits")
        refdot = (ref - self.last) / gait.DT

        feet, J = gait.fk_jacobian(q)
        r = feet + gait.HIP
        # Virtual spring/damper on the trunk, using flat-ground small-angle feedback.
        vx, vy, vz, wx, wy, wz = vel
        total = self.mass * 9.81 + 700 * (gait.HEIGHT - base[2]) - 48 * vz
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
        self.last, self.trim = ref.copy(), trim
        return dict(
            nominal=nominal,
            tau=np.clip(torque, -cap, cap),
            ref=ref,
            target=target,
            weights=weights,
            command=cmd,
            saturated=(abs(torque) > cap),
        )
