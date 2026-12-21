"""Matched differences, pooled descriptive summaries and distance-held-out prediction."""

import csv
from collections import defaultdict
import numpy as np
from design import ROOT, D, H, TICKS
from analyse import write, HORIZONS


def raw():
    with (ROOT / "response.csv").open(encoding="utf-8-sig") as f:
        return [
            {k: v if k in {"leg", "axis", "state", "mask"} else float(v) for k, v in r.items()}
            for r in csv.DictReader(f)
        ]


def groups(rows, keys):
    result = defaultdict(list)
    for r in rows:
        result[tuple(r[k] for k in keys)].append(r)
    for key, vals in result.items():
        yield dict(zip(keys, key)), vals


def summarize(rows):
    stats = []
    for key, group in groups(rows, ("core", "cm", "state", "axis", "ms")):
        a = dict(
            **key,
            n=len(group),
            starts=len({r["start"] for r in group}),
            switch_pct=100 * np.mean([r["switch"] for r in group]),
        )
        for col in (
            "local_gain",
            "world_gain",
            "force_gain",
            "vx_gain",
            "pitch_gain",
            "roll_gain",
            "even",
            "plus_Fz_N",
            "minus_Fz_N",
            "B_gain",
        ):
            vals = [r[col] for r in group]
            a[col + "_q25"], a[col + "_median"], a[col + "_q75"] = np.quantile(vals, [0.25, 0.5, 0.75])
        stats.append(a)
    write("strata.csv", stats)
    lookup = {(r["start"], r["tick"], r["channel"], r["ms"]): r for r in rows if not r["cm"]}
    contrasts = []
    for r in rows:
        if not r["cm"]:
            continue
        base = lookup.get((r["start"], r["tick"], r["channel"], r["ms"]))
        if base is None:
            continue
        a = {k: r[k] for k in ("cm", "start", "tick", "leg", "axis", "ms", "core", "state", "mask")}
        a.update(
            flat_mask=base["mask"], same_mask=int(base["mask"] == r["mask"]), flat_state=base["state"]
        )
        for col in ("local_gain", "world_gain", "force_gain", "vx_gain", "pitch_gain", "roll_gain"):
            a[col] = r[col]
            a["flat_" + col] = base[col]
            a["diff_" + col] = r[col] - base[col]
        contrasts.append(a)
    write("matched.csv", contrasts)


def rms(x):
    return np.sqrt(np.mean(np.square(x)))


def compare(rows):
    # Only dense phases. Estimate signed 12-coordinate response using other start distances.
    # Keep phase-specific rolling history (k=948 and k=1028) separate for diagnostics.
    with np.load(ROOT / "response.npz") as z:
        g = z["gain"][:, :12]
        old = z["v28"][:, :12]
        even = z["even"][:, :12]
    amp = np.array([r["mm"] for r in rows])[:, None]
    p = np.array([[r[k] for k in ("cm", "start", "tick", "channel", "ms")] for r in rows], int)
    h, d, k, c, t = p.T

    # Balance the three training sets by restricting to complete strata, no outcomes used.
    valid = {(int(r["cm"]), int(r["start"]), int(r["tick"])) for r in rows if r["core"]}
    ticks = [a for a in TICKS if all((b, e, a) in valid for b in H for e in D)]
    common = np.isin(k, ticks)
    assert len(ticks) >= 2
    pools = defaultdict(list)
    for i in np.flatnonzero(common):
        pools[k[i], c[i], t[i]].append(i)
    models = {"no_input": np.zeros_like(g), "v28": old}
    for name in ("flat_pairs", "pooled", "split", "height"):
        pred = np.zeros_like(g)
        for ix in pools.values():
            ix = np.asarray(ix)
            for i in ix:
                candidates = ix[d[ix] != d[i]]
                if name == "flat_pairs":
                    candidates = candidates[h[candidates] == 0]
                if name == "split":
                    candidates = candidates[(h[candidates] > 0) == (h[i] > 0)]
                if name == "height":
                    candidates = candidates[h[candidates] == h[i]]
                assert len(candidates) >= 4
                pred[i] = g[candidates].mean(0)
        models[name] = pred
    # Phase-only baseline and four closest initial force profiles at that phase.
    # Both use no terrain label or absolute time. A full gait cycle is 80 ticks.
    f = np.array(
        [[r[l + "_initial_" + a] for l in ("FL", "FR", "RL", "RR") for a in ("Fx", "Fz")] for r in rows]
    )
    phase_pools = defaultdict(list)
    for i in np.flatnonzero(common):
        phase_pools[k[i] % 80, c[i], t[i]].append(i)
    for name in ("phase", "force"):
        pred = np.zeros_like(g)
        for group in phase_pools.values():
            ix = np.array(group)
            for i in ix:
                train = ix[d[ix] != d[i]]
                if name == "force":
                    dist = np.sum((f[train] - f[i]) ** 2, axis=1)
                    train = train[np.argsort(dist)[:4]]
                pred[i] = g[train].mean(0)
        models[name] = pred
    result = []
    for cm in [*H, -1]:
        for ms in HORIZONS:
            use = common & (t == ms) & ((h == cm) if cm >= 0 else (h > 0))
            for name, pred in models.items():
                # Average squared errors over + and - branches; account for even bias.
                e = (pred - g) * amp
                per = [rms(e[use & (d == j)]) for j in D]
                result.append(
                    dict(
                        cm=cm,
                        ms=ms,
                        model=name,
                        ticks=" ".join(map(str, ticks)),
                        n=int(use.sum()),
                        odd_rmse_mm=rms(e[use]),
                        min_fold=min(per),
                        max_fold=max(per),
                        both_rmse_mm=np.hypot(rms(e[use]), rms((even * amp)[use])),
                    )
                )
    write("prediction.csv", result)
    for r in result:
        if r["cm"] == -1 and r["ms"] in (20, 100):
            print(r["ms"], r["model"], r["n"], round(r["odd_rmse_mm"], 4), round(r["both_rmse_mm"], 4))
    return result


if __name__ == "__main__":
    rows = raw()
    summarize(rows)
    compare(rows)
