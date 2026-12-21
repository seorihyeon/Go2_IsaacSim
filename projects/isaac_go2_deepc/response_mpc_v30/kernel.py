"""Finite-step response correction for the 100 ms constant-input MPC horizon."""

import sys
import numpy as np
from plan import ROOT, V28

sys.path.append(str(V28))
from experiment import LIMIT
from features import PERIOD, HORIZON, NY

# Reflection across the sagittal plane swaps diagonal trot phases. Roll and lateral
# commands change sign. Force components (world X, Z) do not.
SWAP = np.array([1, 0, 3, 2])
CHANNELS = (3 * SWAP[:, None] + np.arange(3)).ravel()
SIGN = np.tile([1.0, -1.0, 1.0], 4)
FIELDS = np.r_[np.arange(14), 15]
PRIOR_WEIGHT = 2.0


def reflect(phase, channel, force, slope):
    out = slope.copy()
    out[..., :12] = slope[..., CHANNELS] * SIGN
    out[..., 12] *= -1
    out *= SIGN[channel][:, None, None]
    return (phase + PERIOD // 2) % PERIOD, CHANNELS[channel], force[:, SWAP], out


def collapse(B):
    """Map a command in mm held for 5 blocks to five output vectors per input channel."""
    return B.reshape(PERIOD, HORIZON, 12, HORIZON, NY).sum(1) / LIMIT[None, :, None, None]


def shifts(p, phase):
    return (p - phase + PERIOD // 2) % PERIOD - PERIOD // 2


class Bank:
    def __init__(self, B, phase, channel, force, slope):
        self.prior = collapse(B)
        self.source = phase, channel, force, slope
        phase, ch, f, s = [np.concatenate(pair) for pair in zip(self.source, reflect(*self.source))]
        self.f = f
        self.ch = ch
        self.horizon = np.linspace(1.0, 0.0, HORIZON)
        diff = s - self.prior[phase, ch]
        diff[:, :, 14] = 0  # relative support height was not in the paired measurement matrix
        self.delta = diff
        # Remove phase dependence of the existing response before spatial smoothing.
        self.indices = []
        self.weights = []
        for p in range(PERIOD):
            delta = shifts(p, phase)
            ix = np.flatnonzero(abs(delta) <= 3)
            self.indices.append(ix)
            self.weights.append(np.exp(-0.5 * (delta[ix] / 1.05) ** 2))

    @classmethod
    def load(cls, B, path=ROOT / "responses.npz"):
        with np.load(path) as z:
            return cls(B, *(z[k] for k in ("phase", "channel", "force", "slope")))

    def update(self, p, force):
        """Inputs are phase and per-foot mean normal-force components Fx, Fz in N."""
        ix = self.indices[p]
        f = self.f[ix]
        # Emphasize similar loads for short forecasts, pool within a phase at 100 ms.
        dist = np.sum(((f - force) / np.array([30.0, 45.0])) ** 2, axis=(1, 2))
        own = self.ch[ix] // 3
        edge = (abs(f[np.arange(len(ix)), own, 0]) >= 5) != (abs(force[own, 0]) >= 5)
        support = (f[np.arange(len(ix)), own, 1] >= 5) != (force[own, 1] >= 5)
        w = self.weights[p] * np.where(edge, 0.1, 1.0) * np.where(support, 0.25, 1.0)
        w = w[:, None] * (1.0 - (1.0 - np.exp(-0.5 * dist[:, None])) * self.horizon)
        mass = np.zeros((12, HORIZON))
        correction = np.zeros((12, HORIZON, NY))
        np.add.at(mass, self.ch[ix], w)
        np.add.at(correction, self.ch[ix], w[:, :, None] * self.delta[ix])
        denom = mass + PRIOR_WEIGHT
        return self.prior[p] + correction / denom[:, :, None], mass / denom
