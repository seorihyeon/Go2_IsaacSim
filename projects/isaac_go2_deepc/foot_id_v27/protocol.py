"""Precommitted trial IDs and excitation. Offsets in metres, held for 20 ms."""

import numpy as np

WARM = 400
START = 480
INTERVAL = 4
N = 600
END = START + N * INTERVAL
DURATION = END + 240
TOTAL = WARM + DURATION + 240
AMPLITUDE = np.array([0.003, 0.002, 0.003])
TRIALS = (
    ["legacy", "zero", "single"]
    + [f"fit{i}" for i in range(8)]
    + ["dev0", "dev1", "test0", "test1", "test2"]
)
SEEDS = dict(zip(TRIALS, range(27100, 27100 + len(TRIALS))))


def signal(name):
    """First element of each block acts on the next 4 physics steps."""
    seed = SEEDS[name]
    u = np.zeros((N, 4, 3))
    if name == "single":
        # Each foot alone for 3 s, axes separated by 1 s.
        for i in range(12):
            u[50 * i : 50 * i + 50, i // 3, i % 3] = (
                AMPLITUDE[i % 3] * np.sin(np.arange(50) * np.pi / 25) ** 3
            )
    elif name not in ("legacy", "zero"):
        g = np.random.default_rng(seed)
        for a in range(4):
            for j in range(3):
                pos = 0
                while pos < N:
                    length = int(g.integers(3, 8))
                    u[pos : pos + length, a, j] = g.choice([-1, 1]) * AMPLITUDE[j]
                    pos += length
        # Four block moving average limits reference velocity jumps.
        u[:4] = u[-4:] = 0.0
        u = sum(np.roll(u, i, axis=0) for i in range(4)) / 4.0
    return u
