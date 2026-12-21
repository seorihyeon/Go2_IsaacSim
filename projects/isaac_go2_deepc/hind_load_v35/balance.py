"""Only the vertical wrench during a committed hind-foot crossing changes."""

from pathlib import Path
import sys
import numpy as np
import gait
from foot_control import FootTrot, resolve

V34 = Path(__file__).resolve().parent.parent / "terrain_v34"
sys.path.insert(0, str(V34))
from landing import TerrainTrot as Baseline, centres as centres

sys.path.pop(0)

# Change in trunk height reference (m), and front-to-rear transfer (N).
DZ, TRANSFER = np.meshgrid(np.arange(0, 0.061, 0.005), np.arange(-16.0, 17.0, 2.0))
GRID = np.column_stack((DZ.ravel(), TRANSFER.ravel()))


def select_load(nominal, mix, r, mass, leg, error, rate, deficit, envelope):
    """Receding one-horizon sagittal and lateral moment approximation."""
    # Add spring load, then move equal and opposite force between support pairs.
    # Neither distribution creates a load on a scheduled swing leg.
    direction = mix.copy()
    direction[:2] /= -mix[:2].sum()
    direction[2:] /= mix[2:].sum()
    options = GRID * envelope
    df = (700.0 * options[:, 0, None]) * mix + options[:, 1, None] * direction
    candidates = nominal + df
    valid = ((candidates >= -1.0e-10) & (candidates <= 125.0 + 1.0e-10)).all(axis=1)
    # Linearized short-horizon response to the incremental normal forces.
    look = 0.085
    half = 0.5 * look**2
    dz = half * df.sum(axis=1) / mass
    dr = half * (df @ r[:, 1]) / 0.36
    dp = -half * (df @ r[:, 0]) / 0.95
    hip_gain = dz + 0.1625 * gait.SIDE[leg] * dr + 0.1934 * dp
    zerr, roll, pitch = error
    vz, wx, wy = rate
    cost = (np.maximum(0.0, deficit - hip_gain) / 0.012) ** 2
    cost += 0.60 * ((zerr + 0.045 * vz + dz) / 0.016) ** 2
    cost += 0.55 * ((roll + 0.045 * wx + dr) / 0.075) ** 2
    cost += 0.85 * ((pitch + 0.045 * wy + dp) / 0.09) ** 2
    cost += 0.35 * (options[:, 0] / 0.06) ** 2 + 0.48 * (options[:, 1] / 16.0) ** 2
    choice = int(np.argmin(np.where(valid, cost, np.inf)))
    return options[choice], np.clip(candidates[choice], 0.0, 125.0)


class VerticalLoad(FootTrot):
    # Frozen v27 torque calculation with a single insertion after the vertical
    # load clamp. Untouched branches are checked against v34 by replay.
    def step(
        self,
        elapsed,
        speed,
        duration,
        offset,
        base,
        vel,
        q,
        qd,
        *,
        targets=None,
        offsets=None,
    ):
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
        fz = self.optimize(fz, mix, r, base, vel, roll, pitch)
        fx = 50 * (cmd - vx)
        fy = -70 * vy - 80 * base[1]
        mz = -18 * yaw - 2.5 * wz
        force = np.stack(
            [mix * (fx - mz * r[:, 1] / 0.065), mix * (fy + mz * r[:, 0] / 0.065), fz],
            axis=1,
        )
        # Torque exerted by each leg on the ground opposes desired reaction.
        feed = -np.einsum("lij,li->lj", J, force)
        torque = feed + 56 * (ref - q) + 1.05 * (refdot - qd)
        cap = np.where(qd * torque > 0, 20.2, 23.4) * np.clip(
            (30 - abs(qd)) / 16.5, 0, 1
        )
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


class TerrainTrot(Baseline, VerticalLoad):
    def __init__(self, *args):
        super().__init__(*args)
        self.leg = -1
        self.trace = np.zeros(13)

    def update(self, k, base, foot, force, phase, stopped):
        old = len(self.events)
        super().update(k, base, foot, force, phase, stopped)
        # The v34 planner already latched x0 and the requested foothold.
        # Use only the pre-physics samples available at that lift-off.
        if len(self.events) > old:
            self.leg = -1
            for e in self.events[old:]:
                i = int(e[1])
                if (
                    i >= 2
                    and self.reached[:2].all()
                    and not self.reached[i]
                    and e[2] < gait.RADIUS
                    and e[6] >= gait.RADIUS
                    and e[7] > 0
                ):
                    self.leg = i
        if stopped or (self.leg >= 0 and phase[self.leg] < gait.DUTY):
            self.leg = -1
        if self.leg >= 0:
            self.fraction = (phase[self.leg] - gait.DUTY) / (1.0 - gait.DUTY)
            self.body_z = float(base[2])

    def optimize(self, fz, mix, r, base, vel, roll, pitch):
        chosen = fz
        dz = transfer = deficit = window = 0.0
        i = self.leg
        if i >= 0:
            s = self.fraction
            window = gait.smooth(min(s / 0.20, (1.0 - s) / 0.30))
            # Predict the bottom of a maximally retracted toe in 45 ms.
            hip = (
                self.body_z
                + 0.1934 * (pitch + self.pose[2])
                + 0.1625 * gait.SIDE[i] * (roll + self.pose[1])
            )
            rate = vel[2] + 0.1934 * vel[4] + 0.1625 * gait.SIDE[i] * vel[3]
            deficit = max(0.0, self.top + 0.045 + 0.200 - hip - 0.045 * rate)
            (dz, transfer), chosen = select_load(
                fz,
                mix,
                r,
                self.mass,
                i,
                (float(base[2]) - gait.HEIGHT, roll, pitch),
                vel[2:5],
                deficit,
                window,
            )
        self.trace = np.array([i, window, deficit, dz, transfer, *fz, *chosen])
        return chosen
