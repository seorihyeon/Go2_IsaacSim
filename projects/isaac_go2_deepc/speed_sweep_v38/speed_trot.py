"""Velocity-parameterized v37. Keep the published benchmark folders immutable.

All gait, optimization and measured response parameters are imported from v37
and its dependencies. The path from speed to the old hard-coded literals spans
v34 control, v36 collision checks, and v37 preview and touchdown prediction.
"""

from pathlib import Path
import sys
import numpy as np

V37 = Path(__file__).resolve().parents[1] / "preview_pose_v37"
_saved = sys.path.copy()
sys.path[:0] = [
    str(V37),
    str(V37.parent / "classical_walk_v23"),
    str(V37.parent / "foot_id_v27"),
]
from preview import (
    PreviewTrot,
    gait,
    R,
    GRID,
    HX,
    SWING,
    DT_PLAN,
    LIMIT,
    grid,
    merit,
    pair_index,
    select_pose,
    V36 as V36,
)
from stairs import hips, stroke, LIFT, SAMPLE, profile
from landing import HY

sys.path[:] = _saved


def evaluate(base_x, foot, nominal, flight, poses, speed):
    """Direct FEC on a y-invariant step. Shared sagittal proxy for all pose hypotheses."""
    x = nominal[:, None] + GRID
    z = flight.height(x)
    x0 = foot[:, 0, None]
    z0 = np.maximum(0.0, foot[:, 2, None] - R)
    a, perp, peak = profile(x0, z0, x, z, flight)
    t = SAMPLE
    px = x0 + (x - x0) * gait.smooth((t - 0.3) / 0.4)
    pz = stroke(t, z0, z, a, peak)
    # Each sample has a minimum hip elevation (12 cm swing cap), and
    # a maximum from reach. Compute both bounds before scanning poses.
    hip_x = base_x + HX[:, None] + speed * SWING * t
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
        obstacle = flight.height(px + f * kx + 0.016)
        leg_ok &= (obstacle == 0) | (bot + R + f * kz >= obstacle + 0.016)
    lc = leg_ok.all(axis=1)
    kf = (
        (h[:, 0] <= np.minimum(max_hip, z + R + 0.37))
        & (h[:, 0] >= z + gait.HEIGHT - LIFT)
        & (span.min(axis=1) > 0.09)
        & (span.max(axis=1) < 0.408)
    )
    fc = (bot >= flight.height(px + R) - 1.0e-6).all(axis=1)
    tr = flight.distance(x) >= R + 0.023
    safe = tr & lc & kf & fc
    return safe, (x, z, a, perp, peak, min_hip), tr


def plan(base_x, foot, nominal, flight, previous, speed):
    shift = speed * DT_PLAN
    poses, centre = grid(base_x, flight)
    poses = np.clip(poses, previous - LIMIT, previous + LIMIT)
    safe, info, tr = evaluate(base_x, foot, nominal, flight, poses, speed)
    counts = safe.sum(axis=-1)
    single = select_pose(counts, poses, centre)
    # Appendix E: translate each leg's height-map query at fixed twist and
    # gait. Reproject the virtual take-off onto the known local surface.
    future_x = base_x + shift
    predicted = foot.copy()
    predicted[:, 0] += shift
    predicted[:, 2] = flight.height(predicted[:, 0]) + R
    future, c1 = grid(future_x, flight)
    # Cartesian pose grids stay Cartesian under componentwise projection.
    # The envelope contains all and only poses attainable from some stage-0 node
    # since successive samples are closer than twice their rate allowance.
    future = np.clip(future, poses.min(axis=0) - LIMIT, poses.max(axis=0) + LIMIT)
    next_counts = evaluate(future_x, predicted, nominal + shift, flight, future, speed)[
        0
    ].sum(axis=-1)
    i, j, value = pair_index(
        poses, future, merit(counts, poses, centre), merit(next_counts, future, c1)
    )
    # Empty masks are flagged. A flat patch alone cannot certify reach or collision.
    valid = np.where(counts[i, :, None] > 0, safe[i], tr)
    delta = np.where(valid, np.abs(GRID), np.inf)
    choice = np.argmin(delta, axis=1)
    trace = [
        base_x,
        future_x,
        *previous,
        *poses[i],
        *future[j],
        *poses[single],
        *counts[i],
        *next_counts[j],
        value,
        i,
        j,
    ]
    return poses[i], counts[i], counts[0], choice, info, trace


class SpeedTrot(PreviewTrot):
    def __init__(self, mass, lo, hi, height_cm, advance_cm, velocity_cm_s):
        super().__init__(mass, lo, hi, height_cm, advance_cm)
        if velocity_cm_s not in (10, 20, 30, 40, 50):
            raise ValueError("unsupported benchmark velocity")
        self.speed = velocity_cm_s / 100.0

    def update(self, k, base, foot, force, phase, stopped):
        g = self.flight
        self.contacts(foot, force)
        swing = phase >= gait.DUTY
        lift = swing & ~self.was
        self.was = swing
        if stopped or self.reached.all() or base[0] > g.end + 0.42:
            self.goal[:] = (g.rise * np.count_nonzero(base[0] > g.edges), 0.0, 0.0)
        if not stopped and lift.any() and -0.53 < base[0] < g.end + 0.54:
            self.leg = -1
            nominal = (
                base[0]
                + HX
                + self.speed * SWING
                + (self.speed + self.trim) * gait.PERIOD * 0.5 * gait.DUTY
            )
            add = np.zeros(4)
            mask = (
                self.split
                & ~self.passed[2:]
                & (foot[2:, 0, None] < g.edges + R)
                & (nominal[2:, None] < g.edges + R)
                & (nominal[2:, None] + self.advance >= g.edges)
            )
            add[2:] = self.advance * mask.any(axis=1)
            goal, counts, original, choice, info, trace = plan(
                base[0], foot, nominal + add, g, self.pose, self.speed
            )
            self.preview.append([k, *trace])
            if not self.reached.all() and base[0] <= g.end + 0.42:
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

                # Reuse v35's height optimizer in the target riser's world frame.
                edge = g.index(x) - 1
                if (
                    i >= 2
                    and edge >= 0
                    and self.passed[:2, edge].all()
                    and not self.passed[i, edge]
                    and foot[i, 0] < g.edges[edge] + R
                    and x >= g.edges[edge] + R
                ):
                    self.leg = i
                    self.top = z
        self.pose += np.clip(
            self.goal - self.pose,
            -gait.DT * np.array([0.32, 0.45, 1.10]),
            gait.DT * np.array([0.32, 0.45, 1.10]),
        )

        if stopped or (self.leg >= 0 and phase[self.leg] < gait.DUTY):
            self.leg = -1
        if self.leg >= 0:
            self.fraction = (phase[self.leg] - gait.DUTY) / (1.0 - gait.DUTY)
            self.body_z = float(base[2])

    def control(self, k, t, duration, base, vel, q, qd, foot, force, stopped, action):
        phase = (gait.PHASE + t / gait.PERIOD) % 1.0
        if t >= 0.0:
            self.update(k, base, foot, force, phase, stopped)
        p = self.nominal(t, self.speed, duration, 0.0, base, vel)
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
        ctrl = self.step(
            t, self.speed, duration, 0.0, feedback, vel, q, qd, targets=target
        )
        return ctrl, limited | clipped
