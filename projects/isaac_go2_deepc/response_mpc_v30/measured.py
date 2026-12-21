"""v28 contact-triggered MPC with a v29-measured constant-action response."""

import numpy as np
from kernel import Bank, HORIZON, PERIOD
from controller import ContactMPC, CHANGE, TOL
from experiment import LIMIT, START, DTICKS


class ResponseMPC(ContactMPC):
    def __init__(self):
        super().__init__(transition=True)
        self.bank = Bank.load(self.B)
        self.weight = np.tile(1 / TOL**2, HORIZON) / HORIZON

    def step(self, j, quat, vel, q, normal):
        p = (j + (START - 400) // DTICKS) % PERIOD
        normal = np.asarray(normal, dtype=float)
        if normal.shape != (4, 3) or not np.isfinite(normal).all() or j != self.j:
            raise ValueError("Expected next 50 Hz sample and four finite XYZ normal forces")
        # Derivatives are per mm. Parent optimizes a dimensionless 12-vector.
        slope, mix = self.bank.update(p, normal[:, [0, 2]])
        gain = slope.reshape(12, -1) * LIMIT[:, None]
        self.linear[p] = gain * self.weight
        self.H[p] = self.linear[p] @ gain.T + (self.effort + CHANGE) * np.eye(12)
        action = super().step(j, quat, vel, q, normal)
        assert self.info[0] == p
        self.info.extend([mix.mean(), np.linalg.norm(slope - self.bank.prior[p])])
        return action
