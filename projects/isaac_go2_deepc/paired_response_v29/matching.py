"""Compare complete histories. Never mix different initial conditions in a signed pair."""

import numpy as np
from design import ROOT, file, actions

PRE = ("pose", "q", "qd", "vel", "normal", "step", "last", "trim")
POST = ("nominal", "tau", "sat", "applied")


def ids(z):
    groups = {}
    labels = []
    for i in range(len(z["inputs"])):
        key = tuple(z[name][i, :4].tobytes() for name in PRE)
        labels.append(groups.setdefault(key, len(groups)))
    return np.array(labels)


def cohort(z, n):
    """Use first recurring group with matching zero runs and identical pre-states."""
    group = ids(z)
    count = len(group) // n
    assert count * n == len(group)
    for j in range(count):
        ix = np.arange(j, len(group), count)
        if np.all(group[ix] == group[j]) and all(
            np.array_equal(z[k][ix[0]], z[k][ix[-1]]) for k in PRE + POST
        ):
            return ix
    return None


def load(path):
    with np.load(path) as z:
        return dict(z)


def repeat_spec(key, channels, stage=1):
    src = file(*key) if stage == 1 else repeat_file(key, 1)
    if not src.exists():
        return 1
    z = load(src)
    seq = ids(z)
    if cohort(z, len(actions(channels))) is not None:
        return 1
    return next((p for p in range(2, min(len(seq) // 2, 8) + 1) if np.array_equal(seq[:-p], seq[p:])), 3)


def repeat_file(key, stage=1):
    return ROOT / ("balanced" if stage == 1 else "recheck") / file(*key).name


def records(key, channels):
    src = file(*key)
    path = repeat_file(key)
    n = len(actions(channels))
    for f in [src, path, repeat_file(key, 2)]:
        if not f.exists():
            continue
        z = load(f)
        idx = cohort(z, n)
        if idx is not None:
            return {k: (v[idx] if v.ndim else v) for k, v in z.items()}, f.parent.name, int(idx[0])
    return None, "excluded", -1
