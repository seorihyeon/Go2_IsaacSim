"""Repeated upright risers, identical body, leg, timing and load control to v35."""

from pathlib import Path
import sys
import numpy as np
import gait

V35 = Path(__file__).resolve().parents[1] / "hind_load_v35"
sys.path.insert(0, str(V35))
from balance import TerrainTrot, centres as centres, V34 as V34
from landing import (
    R,
    GRID,
    SAMPLE,
    LIFT,
    SWING,
    HX,
    POSE_GRID,
    stroke,
    hips,
    select_pose,
)

sys.path.pop(0)

DEPTH = 0.28
COUNT = 5


class Flight:
    def __init__(self, height_cm, count=COUNT):
        self.edges = np.arange(count) * DEPTH
        self.rise = height_cm * 0.01
        self.levels = np.arange(1, count + 1) * self.rise
        self.end = self.edges[-1]
        self.top = self.levels[-1]

    def index(self, x):
        return np.searchsorted(self.edges, x, side="right")

    def height(self, x):
        return self.rise * self.index(x)

    def distance(self, x):
        return np.min(abs(np.expand_dims(x, -1) - self.edges), axis=-1)

    def prior(self, base_x):
        shifted = base_x + HX[:, None] - self.edges
        return self.rise * gait.smooth((shifted + 0.33) / 0.29).sum(axis=1)


def clearance(x0, z0, x1, z1, flight):
    """Focchi (16) in the sagittal plane. z is sphere bottom. Last axis samples k/N."""
    u = np.arange(1, 65) / 64.0
    dx, dz = x1 - x0, z1 - z0
    heights = flight.height(np.expand_dims(x0, -1) + np.expand_dims(dx, -1) * u)
    gap = np.maximum(
        0.0, heights - (np.expand_dims(z0, -1) + np.expand_dims(dz, -1) * u)
    )
    c = abs(dx) / np.maximum(1.0e-9, np.hypot(dx, dz))
    peak = gap.max(axis=-1)
    return np.where(peak > 1.0e-6, u[gap.argmax(axis=-1)], 0.5), peak * c, c


def profile(x0, z0, x1, z1, flight):
    apex, perpendicular, cosine = clearance(x0, z0, x1, z1, flight)
    # Convert back to vertical clearance at the same horizontal abscissa.
    peak = z0 + apex * (z1 - z0) + perpendicular / np.maximum(1.0e-6, cosine) + 0.09
    return (
        apex,
        perpendicular,
        np.maximum(np.maximum(z0, z1), np.maximum(z0 + LIFT, peak)),
    )


def evaluate(base_x, foot, nominal, flight, poses):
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


def plan(base_x, foot, nominal, flight):
    # Soft step at nominal footprint centres bounds the support plane prior.
    ground = flight.prior(base_x)
    centre = np.array(
        [ground.mean(), 0.0, -0.40 * np.arctan2(ground[0] - ground[2], HX[0] - HX[2])]
    )
    centre[2] = np.clip(centre[2], -0.10, 0.10)
    poses = np.clip(
        centre + POSE_GRID, [0.0, -0.065, -0.14], [flight.top + 0.025, 0.065, 0.14]
    )
    safe, info, tr = evaluate(base_x, foot, nominal, flight, poses)
    counts = safe.sum(axis=-1)
    index = select_pose(counts, poses, centre)
    # Empty masks are flagged. A flat patch alone cannot certify reach or collision.
    valid = np.where(counts[index, :, None] > 0, safe[index], tr)
    delta = np.where(valid, np.abs(GRID), np.inf)
    choice = np.argmin(delta, axis=1)
    return poses[index], counts[index], counts[0], choice, info


class StairTrot(TerrainTrot):
    def __init__(self, mass, lo, hi, height_cm, advance_cm, count=COUNT):
        super().__init__(mass, lo, hi, height_cm, advance_cm)
        self.flight = Flight(height_cm, count)
        self.dwell = np.zeros((4, count), dtype=int)
        self.passed = np.zeros_like(self.dwell, dtype=bool)
        self.both = np.zeros(count, dtype=int)
        self.split = np.zeros(count, dtype=bool)

    def contacts(self, foot, fz):
        g = self.flight
        on = (
            (foot[:, 0, None] > g.edges + R)
            & (abs(foot[:, 2, None] - R - g.levels) <= 0.015)
            & (fz >= 5.0)
        )
        self.dwell = (self.dwell + 1) * on
        # Contact on a higher tread establishes passage of earlier edges too.
        self.passed |= np.logical_or.accumulate((self.dwell >= 4)[:, ::-1], axis=1)[
            :, ::-1
        ]
        self.reached = self.passed[:, -1].copy()
        supported = np.logical_or.accumulate(on[:2, ::-1], axis=1)[:, ::-1]
        self.both = (self.both + 1) * supported.all(axis=0)
        self.split |= self.both >= 4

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
                + 0.50 * SWING
                + (0.5 + self.trim) * gait.PERIOD * 0.5 * gait.DUTY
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
            goal, counts, original, choice, info = plan(base[0], foot, nominal + add, g)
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
