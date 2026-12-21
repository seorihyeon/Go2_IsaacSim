"""Behavioral checks with hand-calculable wrench and lift-off examples."""

import unittest
from audit import gait, np, sys, ROOT

sys.path.insert(0, str(ROOT.parent / "foot_id_v27"))
import balance
from balance import TerrainTrot, Baseline


class TestBalance(unittest.TestCase):
    def args(self):
        return (
            15.019,
            np.tile([-1.0472, -1.5708, -2.7227], (4, 1)),
            np.tile([1.0472, 3.4907, -0.83776], (4, 1)),
            15,
            1,
        )

    def test_force_split(self):
        # One front right and rear left stance foot. An imposed 4 cm rise
        # adds 28 N equally. An 8 N transfer then yields 60+6 and 70+22 N.
        mix = np.array([0.0, 0.5, 0.5, 0.0])
        nominal = np.array([0.0, 60.0, 70.0, 0.0])
        r = np.array(
            [
                [0.2, 0.16, -0.3],
                [0.2, -0.16, -0.3],
                [-0.2, 0.16, -0.3],
                [-0.2, -0.16, -0.3],
            ]
        )
        from unittest.mock import patch

        with patch.object(balance, "GRID", np.array([[0.04, 8.0]])):
            _, force = balance.select_load(
                nominal, mix, r, 15.0, 3, (0.0, 0.0, 0.0), np.zeros(3), 0.03, 1.0
            )
            np.testing.assert_array_equal(force, [0.0, 66.0, 92.0, 0.0])
        _, force = balance.select_load(
            nominal, mix, r, 15.0, 3, (0.0, 0.0, 0.0), np.zeros(3), 0.0, 1.0
        )
        np.testing.assert_array_equal(force, nominal)
        choice, force = balance.select_load(
            nominal, mix, r, 15.0, 3, (0.0, 0.0, 0.0), np.zeros(3), 0.06, 1.0
        )
        self.assertGreater(force.sum(), 130.0)
        self.assertEqual(force[0] + force[3], 0.0)
        self.assertLessEqual(force.max(), 125.0)
        self.assertAlmostEqual(force.sum() - 130.0, 700 * choice[0])

    def test_crossing_gate(self):
        # At x=+10cm the RR nominal world touchdown is +4.46cm.
        feet = np.array(
            [
                [0.23, 0.16, 0.172],
                [0.23, -0.16, 0.172],
                [-0.12, 0.16, 0.022],
                [-0.08, -0.16, 0.022],
            ]
        )
        base = np.array([0.10, 0.0, 0.40, 0.0, 0.0, 0.0, 1.0])
        phase = np.array([0.625, 0.125, 0.125, 0.625])
        for seen, x, start, stopped, expected in [
            ([1, 1, 0, 0], 0.10, 0.0219, False, 3),
            ([0, 1, 0, 0], 0.10, -0.08, False, -1),
            ([1, 1, 0, 1], 0.10, -0.08, False, -1),
            ([1, 1, 0, 0], 0.10, 0.022, False, -1),
            ([1, 1, 0, 0], -0.10, -0.08, False, -1),
            ([1, 1, 0, 0], 0.10, -0.08, True, -1),
        ]:
            with self.subTest(seen=seen, x=x, start=start):
                c = TerrainTrot(*self.args())
                c.reached[:] = seen
                feet[3, 0] = start
                base[0] = x
                c.update(450, base, feet, np.zeros(4), phase, stopped)
                self.assertEqual(c.leg, expected)
                c.update(
                    480, base, feet, np.zeros(4), np.array([0.0, 0.5, 0.5, 0.0]), False
                )
                self.assertEqual(c.leg, -1)

    def test_torque_and_targets(self):
        # Same sampled state for both controllers. Verify that the modified
        # torque equals the virtual-work contribution of the vertical force.
        before, after = Baseline(*self.args()), TerrainTrot(*self.args())
        for c in (before, after):
            c.reached[:2] = True
        base = np.array([0.10, 0.0, 0.38, 0.0, 0.0, 0.0, 1.0])
        feet = np.array(
            [
                [0.23, 0.16, 0.172],
                [0.23, -0.16, 0.172],
                [-0.12, 0.16, 0.022],
                [-0.08, -0.16, 0.022],
            ]
        )
        q = gait.ik(gait.NEUTRAL)
        for k in range(440, 490):
            args = (
                k,
                (k - 400) * 0.005,
                5.0,
                base,
                np.zeros(6),
                q,
                q * 0.0,
                feet,
                np.zeros(4),
                False,
                np.arange(12),
            )
            b, _ = before.control(*args)
            a, _ = after.control(*args)
            for key in ("target", "nominal", "ref", "command", "weights"):
                np.testing.assert_array_equal(b[key], a[key])
            np.testing.assert_array_equal(before.pose, after.pose)
            if k < 450 or k >= 480:
                np.testing.assert_array_equal(a["tau"], b["tau"])
            if k == 465:
                self.assertGreater(after.trace[3], 0.0)
                self.assertTrue(np.any(abs(a["tau"] - b["tau"]) > 0.01))
                mask = ~(a["saturated"] | b["saturated"])
                delta = after.trace[9:] - after.trace[5:9]
                J = gait.fk_jacobian(q)[1]
                np.testing.assert_allclose(
                    (a["tau"] - b["tau"])[mask],
                    (-delta[:, None] * J[:, 2, :])[mask],
                    atol=1.0e-10,
                )


if __name__ == "__main__":
    unittest.main()
