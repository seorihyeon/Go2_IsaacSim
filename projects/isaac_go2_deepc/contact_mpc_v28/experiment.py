"""Trial sets fixed independently of controller fitting. Input offsets in mm."""

from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
V27 = ROOT.parent / "foot_id_v27"
V26 = ROOT.parent / "classical_swing_v26"
DTICKS = 4
START = 400 + 200
LIMIT = np.tile([3.0, 2.0, 3.0], 4)
EVAL = [(h, d) for h in (0, 8, 10, 11, 12) for d in (92, 96, 100, 104, 108)]
CASES = {
    "train": [(h, d) for d in (90, 94, 98, 102, 106, 110) for h in (5, 7, 9, 10, 11)],
    "hold": [(h, d) for h in (8, 10, 11) for d in (93, 103)],
    "zero": [(h, 100) for h in (0, 10, 11)],
    "mpc": EVAL,
}


def trial_path(mode, h, d):
    return ROOT / mode / "raw" / f"up_{h:02}_50_{d:03}_+00.npz"


def perturb(h, d):
    rng = np.random.default_rng(280000 + 1000 * h + d)
    u = np.zeros((400, 12))
    for j in range(12):
        k = 0
        while k < len(u):
            span = int(rng.integers(2, 7))
            u[k : k + span, j] = rng.choice([-1.0, 1.0]) * LIMIT[j]
            k += span
    u[:3] = 0
    return (u + np.roll(u, 1, 0) + np.roll(u, 2, 0)) / 3
