"""Paired response measurements in world and hip frames, using pre-action samples."""

import csv, hashlib, json
import numpy as np
from design import ROOT, V28, LEGS, AMP, TICKS, source, schedule, actions, file
from matching import records, PRE, POST

LIM = np.tile([3.0, 2.0, 3.0], 4)
OUT = [leg + "_" + a for leg in LEGS for a in "xyz"]
NAMES = (
    OUT
    + ["roll_deg", "pitch_deg", "vx_mps", "vz_mps", "trunk_z_mm"]
    + ["world_" + s for s in OUT]
    + [leg + "_" + a for leg in LEGS for a in ("Fx", "Fz")]
)
HORIZONS = [20, 40, 60, 80, 100]
HIP = np.array([[0.1934, 0.0465, 0], [0.1934, -0.0465, 0], [-0.1934, 0.0465, 0], [-0.1934, -0.0465, 0]])


def write(path, rows):
    with (ROOT / path).open("w", encoding="utf-8-sig", newline="") as stream:
        w = csv.DictWriter(stream, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)


def rotate(q, v, inverse=False):
    a = q[..., :3] * (-1 if inverse else 1)
    return v + 2 * np.cross(a, np.cross(a, v) + q[..., 3:] * v)


def measurements(z, ids):
    ix = np.arange(3, 24, 4)
    poses = z["pose"][:, ix].astype(float)
    base = poses[:, :, 0]
    feet = poses[:, :, ids]
    world = feet[..., :3] + rotate(feet[..., 3:], np.array([-0.002, 0.0, 0.0]))
    local = rotate(base[:, :, None, 3:], world - base[:, :, None, :3], True) - HIP
    x, y, v, w = np.moveaxis(base[..., 3:], -1, 0)
    roll = np.degrees(np.arctan2(2 * (w * x + y * v), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - v * x), -1, 1)))
    normal = z["normal"].astype(float).reshape(len(base), 6, 4, 4, 3).mean(2)
    vel = z["vel"][:, ix]
    body = np.stack([roll, pitch, vel[:, :, 0], vel[:, :, 2], base[:, :, 2] * 1000], axis=2)
    return np.concatenate(
        [
            local.reshape(len(base), 6, 12) * 1000,
            body,
            world.reshape(len(base), 6, 12) * 1000,
            normal[:, :, :, [0, 2]].reshape(len(base), 6, 8),
        ],
        axis=2,
    )


def response(positive, negative, zero, a):
    return (positive - negative) / (2 * a), (positive + negative - 2 * zero) / (2 * a)


def label(fx, fz, top):
    if abs(fx) >= 5:
        return "edge"
    if fz < 5:
        return "free"
    return "upper" if top >= 5 else "lower"


def single(key, channels, z, ids, B):
    h, d, k = key
    assert (int(z["h"]), int(z["d"]), int(z["k"])) == key
    assert all(np.isfinite(z[t]).all() for t in PRE + POST)
    np.testing.assert_array_equal(z["inputs"], actions(channels))
    np.testing.assert_allclose(
        z["applied"], np.repeat(z["inputs"][:, None, :], 20, axis=1), atol=1.0e-10, rtol=0
    )
    for name in PRE:
        assert (z[name][:, :4] == z[name][0, :4]).all()
    for name in PRE + POST:
        np.testing.assert_array_equal(z[name][0], z[name][-1])
    assert (z["nominal"][:, 0] == z["nominal"][0, 0]).all()
    f = z["normal"][0, :4].astype(float).mean(0)
    top = z["step"][0, :4].astype(float).mean(0)
    support = f[:, 2] >= 5
    phase = ((k - 400) // 4) % 20
    y = measurements(z, ids)
    cond = [label(f[i, 0], f[i, 2], top[i, 2]) for i in range(4)]
    # Compare restored start with archived unperturbed run separately.
    with np.load(source(h, d)) as old:
        f0 = old["normal"][k - 3 : k + 1].astype(float).mean(0)
        p0 = old["links"][k - 1]
        t0 = old["step_force"][k - 3 : k + 1].astype(float).mean(0)
        pre = [label(f0[i, 0], f0[i, 2], t0[i, 2]) for i in range(4)]
    assert str(z["source_sha"]) == hashlib.sha256(source(h, d).read_bytes()).hexdigest()
    audit = dict(
        mm=float(np.max(abs(z["pose"][0, 3, :, :3] - p0[:, :3])) * 1000),
        force_N=float(abs(f - f0).max()),
        support_equal=int(np.array_equal(support, f0[:, 2] >= 5)),
        original=" ".join(pre),
        restored=" ".join(cond),
    )
    result = []
    for j in sorted(channels):
        leg = j // 3
        a = AMP[j]
        plus, minus = [np.flatnonzero(z["inputs"][:, j] == sign * a).item() for sign in (1, -1)]
        g, bias = response(y[plus], y[minus], y[0], a)
        assert not g[0].any() and not bias[0].any()
        pred = (np.tile(np.eye(12)[j] / LIM, 5) @ B[phase]).reshape(5, 16)
        info = dict(
            cm=h,
            start=d,
            tick=k,
            phase=phase,
            leg=LEGS[leg],
            axis="xyz"[j % 3],
            channel=j,
            mm=a,
            state=cond[leg],
            support=int(support[leg]),
            mask="".join("1" if s else "0" for s in support),
            Fx_N=f[leg, 0],
            Fz_N=f[leg, 2],
            core=int(k in TICKS),
            **{
                l + "_initial_" + a: f[i, axis]
                for i, l in enumerate(LEGS)
                for axis, a in [(0, "Fx"), (2, "Fz")]
            },
        )
        for m, ms in enumerate(HORIZONS, 1):

            def vals(ix):
                return y[ix, m] - y[0, m]

            pos, neg = vals(plus), vals(minus)
            row = dict(
                **info,
                ms=ms,
                plus_local_mm=pos[j],
                minus_local_mm=neg[j],
                local_gain=g[m, j],
                world_gain=g[m, 17 + j],
                even=bias[m, j],
                B_gain=pred[m - 1, j],
                force_gain=g[m, 30 + leg * 2],
                fore_aft_gain=g[m, 29 + leg * 2],
                roll_gain=g[m, 12],
                pitch_gain=g[m, 13],
                vx_gain=g[m, 14],
                body_z_gain=g[m, 16],
                plus_Fz_N=pos[30 + leg * 2],
                minus_Fz_N=neg[30 + leg * 2],
                switch=int(np.any((y[plus, m, 30::2] >= 5) != (y[minus, m, 30::2] >= 5))),
                zero_end_Fz=y[0, m, 30 + leg * 2],
                sat_leg=int(z["sat"][[plus, minus], : 4 * m, leg].any()),
                sat=int(z["sat"][[plus, minus], : 4 * m].any()),
            )
            result.append((row, g[m], bias[m], pred[m - 1]))
    return audit, result


def process(partial=False):
    plan = schedule()
    ids = json.loads((ROOT / "scene.json").read_text())["feet"]
    B = np.load(V28 / "model.npz")["B"]
    rows = []
    checks = []
    for key, channels in plan.items():
        if not file(*key).exists() and partial:
            continue
        z, mode, offset = records(key, channels)
        item = dict(cm=key[0], start=key[1], tick=key[2], source=mode, offset=offset, n=len(channels))
        if z is not None:
            audit, items = single(key, channels, z, ids, B)
            item.update(audit)
            rows.extend(items)
        checks.append(item)
    if not partial:
        table, gain, even, prior = zip(*rows)
        write("response.csv", table)
        write("audit.csv", checks)
        np.savez_compressed(ROOT / "response.npz", gain=gain, even=even, v28=prior, names=NAMES)
    return rows, checks


if __name__ == "__main__":
    rows, checks = process()
    print(
        len(rows) // 5,
        "signed pairs",
        len(checks),
        "cases",
        sum(r["source"] == "excluded" for r in checks),
        "excluded",
    )
