"""Two-stage ViTAL pose search, using v36 terrain and gait (SI units)."""

from pathlib import Path
import sys
import numpy as np

V36 = Path(__file__).resolve().parents[1] / "stairs_v36"
sys.path.insert(0, str(V36))
import stairs as baseline
from stairs import gait, R, GRID, HX, SWING, POSE_GRID, COUNT, evaluate, select_pose

sys.path.remove(str(V36))

# ViTAL IV-H, Appendix F: Nh=2. One Go2 diagonal exchange per prediction.
DT_PLAN = gait.PERIOD / 2
SHIFT = 0.50 * DT_PLAN
RATE = np.array([0.32, 0.45, 1.10])
LIMIT = RATE * DT_PLAN
SCALE = np.array([0.025, 0.05, 0.075])
PENALTY = 0.025


def grid(base_x, flight):
    # Soft step at nominal footprint centres bounds the support plane prior.
    ground = flight.prior(base_x)
    centre = np.array(
        [ground.mean(), 0.0, -0.40 * np.arctan2(ground[0] - ground[2], HX[0] - HX[2])]
    )
    centre[2] = np.clip(centre[2], -0.10, 0.10)
    poses = np.clip(
        centre + POSE_GRID, [0.0, -0.065, -0.14], [flight.top + 0.025, 0.065, 0.14]
    )
    return poses, centre


def merit(counts, poses, centre):
    # Keep v34/v36's regularized log-product and prior at both stages.
    return np.log(1.0 + counts).sum(axis=1) - PENALTY * np.sum(
        ((poses - centre) / SCALE) ** 2, axis=1
    )


def pair_index(now, future, score, following):
    # (23)-(25): consecutive pose differences penalized in a maximization.
    delta = future[None, :, :] - now[:, None, :]
    reachable = (abs(delta) <= LIMIT + 1.0e-12).all(axis=-1)
    smooth = PENALTY * np.sum((delta / SCALE) ** 2, axis=-1)
    total = np.where(reachable, score[:, None] + following[None, :] - smooth, -np.inf)
    i, j = np.unravel_index(total.argmax(), total.shape)
    assert np.isfinite(total[i, j])
    return i, j, float(total[i, j])


def plan(base_x, foot, nominal, flight, previous):
    poses, centre = grid(base_x, flight)
    poses = np.clip(poses, previous - LIMIT, previous + LIMIT)
    safe, info, tr = evaluate(base_x, foot, nominal, flight, poses)
    counts = safe.sum(axis=-1)
    single = select_pose(counts, poses, centre)
    # Appendix E: translate each leg's height-map query at fixed twist and
    # gait. Reproject the virtual take-off onto the known local surface.
    future_x = base_x + SHIFT
    predicted = foot.copy()
    predicted[:, 0] += SHIFT
    predicted[:, 2] = flight.height(predicted[:, 0]) + R
    future, c1 = grid(future_x, flight)
    # Cartesian pose grids stay Cartesian under componentwise projection.
    # The envelope contains all and only poses attainable from some stage-0 node
    # since successive samples are closer than twice their rate allowance.
    future = np.clip(future, poses.min(axis=0) - LIMIT, poses.max(axis=0) + LIMIT)
    next_counts = evaluate(future_x, predicted, nominal + SHIFT, flight, future)[0].sum(
        axis=-1
    )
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


class PreviewTrot(baseline.StairTrot):
    def __init__(self, mass, lo, hi, height_cm, advance_cm, count=COUNT):
        super().__init__(mass, lo, hi, height_cm, advance_cm, count)
        self.preview = []

    # Frozen v36 update, only the call to plan and logging differ.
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
            goal, counts, original, choice, info, trace = plan(
                base[0], foot, nominal + add, g, self.pose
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
