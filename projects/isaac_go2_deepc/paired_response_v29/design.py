"""Paired interventions, positive before negative for half the channels."""

from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
V28 = ROOT.parent / "contact_mpc_v28"
H = (0, 8, 10, 11)
D = (92, 96, 100, 104, 108)
TICKS = (948, 972, 988, 1028)
LEGS = ("FL", "FR", "RL", "RR")
AMP = np.tile([1.0, 2.0 / 3, 1.0], 4)
WARM = 8
END = 20


def source(h, d):
    return V28 / "zero" / "raw" / f"up_{h:02}_50_{d:03}_+00.npz"


def schedule():
    # Same walking phases everywhere. Extra interventions target a riser contact
    # and the same leg/time on flat terrain for comparison.
    plan = {(h, d, k): set(range(12)) for h in H for d in D for k in TICKS}
    for h in H[1:]:
        for d in D:
            with np.load(source(h, d)) as z:
                f = z["normal"][:, :, 0]
            ix = np.arange(800, 1121, 4)
            force = abs(f[ix[:, None] - np.arange(4)].mean(1))
            for leg in range(4):
                i = force[:, leg].argmax()
                if force[i, leg] < 5:
                    continue
                for cm in (h, 0):
                    plan.setdefault((cm, d, int(ix[i])), set()).update(range(3 * leg, 3 * leg + 3))
    return plan


def file(h, d, k):
    return ROOT / "raw" / f"h{h:02}_d{d:03}_t{k:04}.npz"


def actions(channels):
    u = [np.zeros(12)]
    for j in sorted(channels):
        v = np.zeros(12)
        v[j] = AMP[j] * (-1 if j % 2 else 1)
        u.extend([v, -v])
    u.append(np.zeros(12))
    return np.stack(u)
