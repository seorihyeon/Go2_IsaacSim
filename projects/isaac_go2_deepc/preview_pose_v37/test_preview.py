"""Controls isolated from Isaac Sim. Existing v36 recordings supply test states."""

from pathlib import Path
import json, sys, unittest
from unittest.mock import patch
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path[:0] = [str(ROOT.parent / n) for n in ("classical_walk_v23", "foot_id_v27")]
import preview as v
from verify_stairs import judge, V36


def trial(h, a, d):
    p = V36 / "main" / str(a) / f"up_{h:02}_50_{d:03}_+00.npz"
    with np.load(p) as f:
        z = dict(f)
    _, foot, stop, _ = judge.load(p)
    meta = json.loads(next((V36 / "main").glob("*scene.json")).read_text())
    return (meta["mass"], meta["lo"], meta["hi"], h, a), z, foot, stop


class PreviewTests(unittest.TestCase):
    def test_preview_changes_first_decision(self):
        # Single-stage advantage .01 is smaller than the .025 transition cost.
        states = np.array([[0, 0, 0], [0.025, 0, 0]])
        for preferred, expect in [
            ([1.0, 0.0], (0, 0, 1.01)),
            ([0.0, 1.0], (1, 1, 1.0)),
        ]:
            result = v.pair_index(
                states, states, np.array([0.01, 0]), np.array(preferred)
            )
            np.testing.assert_allclose(result, expect)

    def test_limits_and_sign(self):
        states = np.zeros((1, 3))
        for dim, cap in enumerate([0.064, 0.09, 0.22]):
            for direction in [1, -1]:
                future = np.zeros((3, 3))
                future[1:, dim] = direction * np.array([cap, cap + 1e-6])
                a, b, score = v.pair_index(
                    states, future, np.array([0.0]), np.array([1.0, 2.0, 30.0])
                )
                self.assertEqual((a, b), (0, 1))
                self.assertAlmostEqual(
                    score, 2.0 - 0.025 * (cap / [0.025, 0.05, 0.075][dim]) ** 2
                )
        np.testing.assert_allclose(
            v.merit(
                np.array([[1, 1, 0, 0]]), np.array([[0.025, 0.0, 0.0]]), np.zeros(3)
            ),
            [np.log(4) - 0.025],
        )

    def test_real_transition(self):
        # At 3.25 s the hind pair spans the floor and first step.
        args, z, foot, _ = trial(7, 0, 100)
        c = v.PreviewTrot(*args)
        k = 1050
        c.pose[:] = z["pose_ref"][k - 1]
        c.trim = 0.09420678520202636
        base = z["links"][k - 1, 0].copy()
        base[1] -= 28
        phase = np.array([0.125, 0.625, 0.625, 0.125])
        c.update(k, base, foot[k - 1], z["tread_force"][k, :, :, 2], phase, False)
        self.assertEqual(len(c.plans), 1)
        rec = np.asarray(c.preview[-1])
        self.assertAlmostEqual(rec[2] - rec[1], 0.10)
        # Independent optimization. Assemble 36+36 poses and check every
        # feasible pair using only the original terrain evaluator.
        g = v.baseline.Flight(7)
        x = base[0]
        nominal = (
            x
            + np.array([0.1934, 0.1934, -0.1934, -0.1934])
            + 0.076
            + (0.5 + c.trim) * 0.124
        )
        cap = np.array([0.064, 0.09, 0.22])
        prior = z["pose_ref"][k - 1]
        stages = []
        for step in (0, 1):
            offset = 0.1 * step
            ground = g.prior(x + offset)
            tilt = np.clip(-0.4 * np.arctan2(ground[0] - ground[2], 0.3868), -0.1, 0.1)
            ref = np.array([np.mean(ground), 0, tilt])
            poses = np.array(
                [
                    ref + [dz, rr, pp]
                    for dz in (0, -0.025, 0.025, 0.05)
                    for rr in (0, -0.05, 0.05)
                    for pp in (0, -0.075, 0.075)
                ]
            )
            poses = np.clip(poses, [0, -0.065, -0.14], [0.375, 0.065, 0.14])
            positions = foot[k - 1].copy()
            if not step:
                poses = np.clip(poses, prior - cap, prior + cap)
            else:
                positions[:, 0] += 0.1
                positions[:, 2] = 0.022 + 0.07 * np.sum(
                    positions[:, 0, None] >= [0, 0.28, 0.56, 0.84, 1.12], axis=1
                )
                poses = np.clip(
                    poses, stages[0][0].min(0) - cap, stages[0][0].max(0) + cap
                )
            safe, _, _ = v.baseline.evaluate(
                x + offset, positions, nominal + offset, g, poses
            )
            scores = [
                np.log(np.prod(1 + mask.sum(axis=1))) - 0.025 * np.dot(y, y)
                for mask, y in zip(safe, (poses - ref) / [0.025, 0.05, 0.075])
            ]
            stages.append((poses, scores))
        (poses, a), (future, b) = stages
        pairs = [
            (a[i] + b[j] - 0.025 * np.sum(((p - q) / [0.025, 0.05, 0.075]) ** 2), i, j)
            for i, p in enumerate(poses)
            for j, q in enumerate(future)
            if np.all(abs(p - q) <= cap + 1e-12)
        ]
        value, i, j = max(pairs, key=lambda item: item[0])
        self.assertTrue(poses[i, 0] > poses[np.argmax(a), 0] + 0.01)
        self.assertAlmostEqual(poses[i, 0], prior[0] + 0.064)
        self.assertAlmostEqual(rec[23], value)
        np.testing.assert_allclose(rec[6:9], poses[i])
        np.testing.assert_allclose(rec[9:12], future[j])
        np.testing.assert_allclose(c.goal, poses[i])
        self.assertAlmostEqual(c.pose[0], prior[0] + 0.0016)

    def test_only_search_changed(self):
        # Inject v36 decisions on the same states to isolate every downstream
        # quantity including torques, IK, leg thresholds, load gate and trim.
        def original(x, f, n, g, previous):
            return (*v.baseline.plan(x, f, n, g), [])

        with patch.object(v, "plan", original):
            for h, a, d in [(5, 2, 96), (6, 6, 108), (7, 0, 100), (15, 1, 104)]:
                args, z, feet, stop = trial(h, a, d)
                c = v.PreviewTrot(*args)
                baseline = v.baseline.StairTrot(*args)
                for k in range(399, len(feet)):
                    base = z["links"][k - 1, 0].copy()
                    base[1] -= 4 * h
                    state = (
                        k,
                        (k - 400) * 0.005,
                        (stop - 400) * 0.005 if k >= stop else 12.0,
                        base,
                        z["vel"][k],
                        z["q"][k],
                        z["qd"][k],
                        feet[k - 1],
                        z["tread_force"][k, :, :, 2],
                        k >= stop,
                        z["u"][k],
                    )
                    ctrl, limited = c.control(*state)
                    old, _ = baseline.control(*state)
                    if k < 400:
                        continue
                    for item in ("tau", "ref", "target"):
                        self.assertTrue(
                            np.array_equal(ctrl[item], old[item]),
                            (k, item),
                        )
                    # World-link snapshots are float32. Reconstructed foot
                    # centres can change a float32 reference by one ulp.
                    for item, atol in (("tau", 3e-6), ("ref", 3e-7)):
                        self.assertLessEqual(
                            np.max(np.abs(ctrl[item].astype(np.float32) - z[item][k])),
                            atol,
                        )
                    for actual, name in [
                        (limited, "limited"),
                        (c.pose, "pose_ref"),
                        (c.trace, "load_plan"),
                        (c.passed.sum(axis=1), "progress"),
                    ]:
                        self.assertTrue(np.array_equal(actual, z[name][k]), (k, name))
                np.testing.assert_allclose(c.events, z["events"], atol=1e-7)
                np.testing.assert_allclose(c.plans, z["plans"], atol=1e-7)


if __name__ == "__main__":
    unittest.main()
