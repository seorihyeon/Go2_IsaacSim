"""Locate contact near the first riser that at least one foot did not clear.
Only geometry and the x component of *normal* force. No inference of friction.
"""

import csv
import collections
import numpy as np
from audit import ROOT, EDGES, LEGS, path, judge


def measure(p):
    root, feet, stop, _ = judge.load(p)
    h = int(p.stem.split("_")[1])
    with np.load(p) as z:
        levels = z["progress"][stop - 1]
        force = z["tread_force"][:stop]
    j = int(levels.min())
    peak = np.argmax(root[399:stop, 0]) + 399
    info = dict(
        FL=levels[0],
        FR=levels[1],
        RL=levels[2],
        RR=levels[3],
        peak_body_x_cm=100 * root[peak, 0],
        peak_time_s=(peak - 399) * 0.005,
        next_step=j + 1 if j < 5 else "",
        rear_contact=0,
        front_contact=0,
        leg="",
        peak_fx_N="",
        at_s="",
        foot_x_cm="",
        bottom_cm="",
        short_cm="",
    )
    if j == 5:
        return info
    # Match force k to world positions k-1. Include at most 250 ms after
    # maximal forward progress, avoiding later collisions during the fall.
    ticks = np.arange(400, min(stop, peak + 1 + 50 + 1))
    x = feet[ticks - 1, :, 0]
    bottom = feet[ticks - 1, :, 2] - 0.022
    deficit = (j + 1) * h * 0.01 - bottom
    fx = force[ticks, :, j, 0]
    contact = (
        (abs(x + 0.022 - EDGES[j]) < 0.005)
        & (deficit > 0)
        & (fx < -5.0)
        & (levels == j)
    )
    if contact.any():
        k, i = np.unravel_index(np.where(contact, fx, 0).argmin(), fx.shape)
        info.update(
            rear_contact=int(contact[:, 2:].any()),
            front_contact=int(contact[:, :2].any()),
            leg=LEGS[i],
            peak_fx_N=fx[k, i],
            at_s=(ticks[k] - 400) * 0.005,
            foot_x_cm=100 * x[k, i],
            bottom_cm=100 * bottom[k, i],
            short_cm=100 * deficit[k, i],
        )
    return info


def run():
    rows = []
    with (ROOT / "trials.csv").open(encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            h, a, d = map(int, (r["cm"], r["advance_cm"], r["start_cm"]))
            info = measure(path(a, h, d))
            assert min(info[l] for l in LEGS) == int(r["all_level"])
            rows.append(
                dict(
                    cm=h, advance_cm=a, start_cm=d, straight=int(r["straight"]), **info
                )
            )
    judge.write(ROOT / "corners.csv", rows)
    for h in sorted({r["cm"] for r in rows}):
        g = [r for r in rows if r["cm"] == h and not r["straight"]]
        freq = collections.Counter(
            (r["next_step"], r["rear_contact"], r["front_contact"]) for r in g
        )
        print(h, len(g), dict(freq))


if __name__ == "__main__":
    run()
