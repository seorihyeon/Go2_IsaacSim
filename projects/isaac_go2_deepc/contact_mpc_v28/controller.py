"""Receding-horizon foot corrections for the simulated 0.5 m/s box40 trot."""

import numpy as np
from experiment import ROOT, LIMIT
from features import Memory, history, HORIZON, ORDER, PERIOD

# Relative to phase-conditioned flat reference. Scale of a unit tracking error.
TOL = np.r_[np.tile([32.0, 28.0, 28.0], 4), 3.0, 6.0, 16.0, 0.10]
EFFORT = 0.08
TRANSITION_EFFORT = 1.0
CHANGE = 0.35
SLEW = 1.0 / 3


def solve_box(H, g, previous):
    """Minimize 0.5 x'Hx + g'x over the intersection of amplitude and slew bounds."""
    low = np.maximum(-1.0, previous - SLEW)
    high = np.minimum(1.0, previous + SLEW)
    x = previous.copy()
    eta = 1.0 / np.abs(H).sum(1).max()
    for _ in range(40):
        proposal = np.clip(x - eta * (H @ x + g), low, high)
        if np.max(np.abs(proposal - x)) < 1.0e-8:
            return proposal
        x = proposal
    raise ArithmeticError("Box QP failed to converge")


class ContactMPC:
    """One per episode. Call every 20 ms starting at walking time 1.0 s."""

    def __init__(self, file=ROOT / "model.npz", *, transition=True):
        with np.load(file) as z:
            self.mean, self.A, self.B, self.ref = [z[key] for key in ("mean", "A", "B", "ref")]
        self.memory = Memory()
        self.j = 0
        self.transition = transition
        self.until = -1
        self.effort = TRANSITION_EFFORT if transition else EFFORT
        # One constant 12-vector for five future blocks, reoptimized at each block.
        gain = self.B.reshape(len(self.mean), HORIZON, 12, -1).sum(1)
        weights = np.tile(1 / TOL**2, HORIZON) / HORIZON
        self.linear = gain * weights
        self.H = self.linear @ gain.transpose(0, 2, 1) + (self.effort + CHANGE) * np.eye(12)

    def step(self, j, quat, vel, q, normal):
        if j != self.j:
            raise ValueError("Expected contiguous 50 Hz samples")
        m = self.memory
        p = m.observe(j, quat, vel, q, normal)
        y = m.y[-1]
        delta = np.zeros(12)
        improvement = 0.0
        active = 0
        # A riser normal or unequal loaded-foot heights indicate a step.
        # Keep the correction available for one gait cycle after the last cue.
        if np.max(np.abs(y[24:28])) >= 5.0 or m.sensor.spread >= 0.025:
            self.until = j + PERIOD
        if len(m.y) == ORDER:
            prev = m.u[-1] / LIMIT
            if (
                np.linalg.norm(y[12:14]) > 35
                or not y[16:20].any()
                or (self.transition and j >= self.until)
            ):
                # Outside the identification region, return smoothly to nominal gait.
                delta = prev - np.clip(prev, -SLEW, SLEW)
            else:
                x = history(m.y, m.u, p, self.mean)
                error = x @ self.A[p]
                g = self.linear[p] @ error - CHANGE * prev
                delta = solve_box(self.H[p], g, prev)
                improvement = (prev - delta) @ (self.H[p] @ ((prev + delta) * 0.5) + g)
                active = 1
        action = LIMIT * delta
        self.info = [p, active, improvement, *y]
        m.u.append(action.copy())
        self.j += 1
        return action
