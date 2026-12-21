"""Single-riser adaptation of ViTAL (VFA/VPA) and Focchi et al. (16), SI."""

import numpy as np
import gait
from foot_control import FootTrot

R = gait.RADIUS
LIFT = 0.12
SWING = gait.PERIOD * (1 - gait.DUTY)
GRID = np.arange(-8, 9) * 0.01
HX, HY = gait.HIP[:, :2].T
SIDE_Y = HY + gait.NEUTRAL[:, 1]
POSE_GRID = (
    np.array(
        np.meshgrid(
            [0.0, -0.025, 0.025, 0.05],
            [0.0, -0.05, 0.05],
            [0.0, -0.075, 0.075],
            indexing="ij",
        )
    )
    .reshape(3, -1)
    .T
)
SAMPLE = np.array(
    [
        0.15,
        0.3,
        0.4,
        0.5,
        0.6,
        0.7,
        0.85,
        1.0,
        1.0 + 0.5 * gait.DUTY / (1 - gait.DUTY),
        1.0 / (1 - gait.DUTY),
    ]
)[:, None, None]


def clearance(x0, z0, x1, z1, top):
    """Focchi (16) in the sagittal plane. z is sphere bottom. Last axis samples k/N."""
    u = np.arange(1, 65) / 64.0
    dx, dz = x1 - x0, z1 - z0
    heights = top * (np.expand_dims(x0, -1) + np.expand_dims(dx, -1) * u >= 0)
    gap = np.maximum(
        0.0, heights - (np.expand_dims(z0, -1) + np.expand_dims(dz, -1) * u)
    )
    c = abs(dx) / np.maximum(1.0e-9, np.hypot(dx, dz))
    peak = gap.max(axis=-1)
    return np.where(peak > 1.0e-6, u[gap.argmax(axis=-1)], 0.5), peak * c, c


def profile(x0, z0, x1, z1, top):
    apex, perpendicular, cosine = clearance(x0, z0, x1, z1, top)
    # Convert back to vertical clearance at the same horizontal abscissa.
    peak = z0 + apex * (z1 - z0) + perpendicular / np.maximum(1.0e-6, cosine) + 0.09
    return (
        apex,
        perpendicular,
        np.maximum(np.maximum(z0, z1), np.maximum(z0 + LIFT, peak)),
    )


def stroke(s, z0, z1, apex, peak):
    # Preserve the box40 horizontal law. Peak station maps to the middle 40%.
    mid = 0.3 + 0.4 * apex
    rise = 0.30 + 0.25 * (mid - 0.5)
    fall = 0.70 + 0.25 * (mid - 0.5)
    shoulder = peak - np.minimum(
        0.012, 0.25 * np.maximum(0.0, peak - np.maximum(z0, z1))
    ) * (z1 > z0 + 0.02)
    hump = np.minimum(
        gait.smooth((s - rise) / (mid - rise)), gait.smooth((fall - s) / (fall - mid))
    )
    return (
        z0
        + (shoulder - z0) * np.sin(np.clip(s / rise, 0, 1) * np.pi / 2) ** 2
        + (z1 - shoulder)
        * np.sin(np.clip((s - fall) / (1.0 - fall), 0, 1) * np.pi / 2) ** 2
        + (peak - shoulder) * hump
    )


def hips(poses):
    z, roll, pitch = poses.T[:, :, None]
    return gait.HEIGHT + z - HX * np.sin(pitch) + SIDE_Y * np.sin(roll) * np.cos(pitch)


def select_pose(counts, candidates, centre):
    # Log of regularized product (19), favour the support plane in ties.
    merit = np.log(1.0 + counts).sum(axis=1)
    merit -= 0.025 * np.sum(((candidates - centre) / [0.025, 0.05, 0.075]) ** 2, axis=1)
    return int(merit.argmax())


def evaluate(base_x, foot, nominal, top, poses):
    """Direct FEC on a y-invariant step. Shared sagittal proxy for all pose hypotheses."""
    x = nominal[:, None] + GRID
    z = (x >= 0) * top
    x0 = foot[:, 0, None]
    z0 = np.maximum(0.0, foot[:, 2, None] - R)
    a, perp, peak = profile(x0, z0, x, z, top)
    t = SAMPLE
    px = x0 + (x - x0) * gait.smooth((t - 0.3) / 0.4)
    pz = stroke(t, z0, z, a, peak)
    # Each sample has a minimum hip elevation (12 cm swing cap), and
    # a maximum from reach. Compute both bounds before scanning poses.
    hip_x = base_x + HX[:, None] + 0.5 * SWING * t
    dx = px - hip_x
    min_hip = np.max(pz + gait.HEIGHT - LIFT, axis=0)
    max_hip = np.min(pz + R + np.sqrt(np.maximum(0.0, 0.403**2 - dx**2)), axis=0)
    # Early swing can be capped. Evaluate capped path separately for FC and LC.
    h = hips(poses)[:, None, :, None]
    bot = np.clip(pz, h - R - 0.37, h - gait.HEIGHT + LIFT)
    length = h - (bot + R)
    span = np.hypot(dx, length)
    # Flexed knee with equal link lengths. Test shank at quarter intervals.
    bend = np.sqrt(np.maximum(0.0, gait.L**2 - 0.25 * span**2)) / np.maximum(
        0.001, span
    )
    kx = -0.5 * dx - length * bend
    kz = 0.5 * length - dx * bend
    leg_ok = np.ones_like(bot, dtype=bool)
    for f in (0.25, 0.5, 0.75, 1.0):
        leg_ok &= (px + f * kx < -0.016) | (bot + R + f * kz >= top + 0.016)
    lc = leg_ok.all(axis=1)
    kf = (
        (h[:, 0] <= np.minimum(max_hip, z + R + 0.37))
        & (h[:, 0] >= z + gait.HEIGHT - LIFT)
        & (span.min(axis=1) > 0.09)
        & (span.max(axis=1) < 0.408)
    )
    fc = ((px < -R) | (bot >= top - 1.0e-6)).all(axis=1)
    tr = abs(x) >= R + 0.023
    safe = tr & lc & kf & fc
    return safe, (x, z, a, perp, peak, min_hip), tr


def plan(base_x, foot, nominal, top):
    # Soft step at nominal footprint centres bounds the support plane prior.
    ground = top * gait.smooth((base_x + HX + 0.33) / 0.29)
    centre = np.array(
        [ground.mean(), 0.0, -0.40 * np.arctan2(ground[0] - ground[2], HX[0] - HX[2])]
    )
    centre[2] = np.clip(centre[2], -0.10, 0.10)
    poses = np.clip(
        centre + POSE_GRID, [0.0, -0.065, -0.14], [top + 0.025, 0.065, 0.14]
    )
    safe, info, tr = evaluate(base_x, foot, nominal, top, poses)
    counts = safe.sum(axis=-1)
    index = select_pose(counts, poses, centre)
    # Empty masks are flagged. A flat patch alone cannot certify reach or collision.
    valid = np.where(counts[index, :, None] > 0, safe[index], tr)
    delta = np.where(valid, np.abs(GRID), np.inf)
    choice = np.argmin(delta, axis=1)
    return poses[index], counts[index], counts[0], choice, info


class TerrainTrot(FootTrot):
    def __init__(self, mass, lo, hi, height_cm, advance_cm):
        super().__init__(mass, lo, hi)
        self.top = height_cm * 0.01
        self.advance = advance_cm * 0.01
        self.pose = np.zeros(3)
        self.goal = np.zeros(3)
        self.events, self.plans = [], []
        self.bias, self.start, self.level, self.bottom, self.peak = np.zeros((5, 4))
        self.apex = np.full(4, 0.5)
        self.was = np.zeros(4, dtype=bool)
        self.active = np.zeros(4, dtype=bool)
        self.reached = np.zeros(4, dtype=bool)
        self.dwell = np.zeros(4, dtype=int)
        self.both = 0
        self.split = False

    def _plan(self, *args):
        p, w, v, u, r, b, y = super()._plan(*args)
        return p, w, v, u, r - self.pose[1], b - self.pose[2], y

    def update(self, k, base, foot, force, phase, stopped):
        on = (
            (foot[:, 0] > R)
            & (abs(foot[:, 2] - R - self.top) <= 0.015)
            & (force >= 5.0)
        )
        self.dwell = (self.dwell + 1) * on
        self.reached |= self.dwell >= 4
        self.both = (self.both + 1) if on[:2].all() else 0
        self.split |= self.both >= 4
        swing = phase >= gait.DUTY
        lift = swing & ~self.was
        self.was = swing
        if stopped or self.reached.all() or base[0] > 0.42:
            self.goal[:] = (self.top if base[0] > 0 else 0.0, 0.0, 0.0)
        if not stopped and lift.any() and self.top and -0.53 < base[0] < 0.54:
            # Predict nominal world touchdown with the commanded forward speed.
            nominal = (
                base[0]
                + HX
                + 0.50 * SWING
                + (0.5 + self.trim) * gait.PERIOD * 0.5 * gait.DUTY
            )
            add = np.zeros(4)
            if self.split:
                add[2:] = self.advance * (
                    (~self.reached[2:])
                    & (foot[2:, 0] < R)
                    & (nominal[2:] < R)
                    & (nominal[2:] + self.advance >= 0)
                )
            goal, counts, original, choice, info = plan(
                base[0], foot, nominal + add, self.top
            )
            if not self.reached.all() and base[0] <= 0.42:
                self.goal[:] = goal
            self.plans.append([k, *self.goal, *counts, *original])
            for i in np.flatnonzero(lift):
                j = choice[i]
                x, z, a, perp, peak, needed = (v[i, j] for v in info)
                self.start[i] = self.bias[i]
                self.bias[i] = x - nominal[i]
                self.bottom[i] = max(0.0, foot[i, 2] - R)
                self.level[i] = z
                self.peak[i], self.apex[i] = peak, a
                self.active[i] = True
                self.events.append(
                    [
                        k,
                        i,
                        foot[i, 0],
                        self.bottom[i],
                        nominal[i],
                        add[i],
                        x,
                        z,
                        counts[i],
                        a,
                        perp,
                        peak,
                        needed,
                    ]
                )
        self.pose += np.clip(
            self.goal - self.pose,
            -gait.DT * np.array([0.32, 0.45, 1.10]),
            gait.DT * np.array([0.32, 0.45, 1.10]),
        )

    def control(self, k, t, duration, base, vel, q, qd, foot, force, stopped, action):
        phase = (gait.PHASE + t / gait.PERIOD) % 1.0
        if t >= 0.0:
            self.update(k, base, foot, force, phase, stopped)
        p = self.nominal(t, 0.50, duration, 0.0, base, vel)
        target = p.copy()
        if self.active.any():
            s = np.clip((phase - gait.DUTY) / (1.0 - gait.DUTY), 0.0, 1.0)
            swing = (phase >= gait.DUTY) & self.active
            fade = 1.0 - gait.smooth((t - duration) / SWING) if stopped else 1.0
            dx = np.where(
                swing,
                self.start + (self.bias - self.start) * gait.smooth((s - 0.3) / 0.4),
                self.bias,
            )
            target[:, 0] += fade * dx
            z = np.where(
                swing,
                stroke(s, self.bottom, self.level, self.apex, self.peak),
                self.level,
            )
            # Finish on the local ground, returning to box40 during braking.
            rise, roll, pitch = self.pose
            local = (
                (z + R - gait.HEIGHT - rise + np.sin(pitch) * (HX + target[:, 0]))
                / np.cos(pitch)
                - np.sin(roll) * (HY + target[:, 1])
            ) / np.cos(roll)
            target[:, 2] += fade * (
                np.clip(local, -0.37, R - gait.HEIGHT + LIFT) - target[:, 2]
            )
        target += action.reshape(4, 3) * 0.001
        # Keep the requested foot inside the annulus even on a missed touchdown.
        length = np.linalg.norm(target, axis=1)
        limited = length > 0.422
        target[limited] *= 0.422 / length[limited, None]
        angles = gait.ik(target)
        bounded = np.clip(angles, self.lo + 1.0e-6, self.hi - 1.0e-6)
        clipped = (bounded != angles).any(axis=1)
        if clipped.any():
            target[clipped] = gait.fk_jacobian(bounded)[0][clipped]
        feedback = base.copy()
        feedback[2] -= self.pose[0]
        ctrl = super().step(
            t, 0.50, duration, 0.0, feedback, vel, q, qd, targets=target
        )
        return ctrl, limited | clipped


def centres(links):
    feet = links.astype(float)
    q = feet[:, 3:6]
    c = np.array([gait.TOE_X, 0.0, 0.0])
    return feet[:, :3] + c + 2 * np.cross(q, np.cross(q, c) + feet[:, 6:7] * c)
