import unittest
import numpy as np
from test_landing import ml, gait


class Transfer(unittest.TestCase):
    def test_go2_pose_search(self):
        # At +3 cm, rear nominal = -2.54 cm. With the 4.5 cm margin,
        # -4.54 cm is the nearest valid landing. The front is on top.
        x = 0.03
        feet = np.array(
            [
                [0.1614, 0.1625, 0.142],
                [0.1614, -0.1625, 0.142],
                [-0.2254, 0.1625, 0.022],
                [-0.2254, -0.1625, 0.022],
            ]
        )
        nom = np.array([0.3614, 0.3614, -0.0254, -0.0254])
        pose, n, old, choice, info = ml.plan(x, feet, nom, 0.12)
        self.assertGreater(np.prod(n + 1), np.prod(old + 1))
        self.assertAlmostEqual(pose[1], 0.0)
        np.testing.assert_allclose(
            info[0][np.arange(4), choice], [0.3614, 0.3614, -0.0454, -0.0454]
        )

    def test_touch_and_swing(self):
        base = np.array([0.03, 0.0, 0.39, 0.0, 0.0, 0.0, 1.0])
        feet = np.array(
            [
                [0.1614, 0.1625, 0.142],
                [0.1614, -0.1625, 0.142],
                [-0.2254, 0.1625, 0.022],
                [-0.2254, -0.1625, 0.022],
            ]
        )
        for n_ticks, advance, expected in [
            (3, 6, 0.0),
            (4, 2, 0.0),
            (4, 3, 0.03),
            (4, 6, 0.06),
        ]:
            with self.subTest(contact=n_ticks, input=advance):
                ctl = ml.TerrainTrot(
                    15.019, np.full((4, 3), -4), np.full((4, 3), 4), 12, advance
                )
                for k in range(451 - n_ticks, 451):
                    phase = (gait.PHASE + (k - 400) * 0.005 / 0.40) % 1.0
                    ctl.update(
                        k, base, feet, np.array([5.0, 5.0, 0.0, 0.0]), phase, False
                    )
                self.assertEqual(len(ctl.events), 2)
                front, rear = ctl.events
                self.assertEqual(front[5], 0.0)
                self.assertEqual(rear[1], 3)
                self.assertAlmostEqual(rear[4], -0.0254)
                self.assertAlmostEqual(rear[5], expected)
                # At +3 cm both +/-5 cm are equally close to the shifted centre.
                self.assertGreaterEqual(abs(rear[6]), 0.045)
                if advance != 3:
                    self.assertEqual(rear[7], 0.12 if expected else 0.0)
                if advance == 6 and n_ticks == 4:
                    # The nearest upper patch is +5.46 cm. Starting at -22.54 cm,
                    # the first sample over the riser is ceil(64 * 22.54 / 28).
                    self.assertAlmostEqual(rear[6], 0.0546)
                    self.assertAlmostEqual(rear[9], 52 / 64)
                    self.assertAlmostEqual(rear[10], 0.0225 * 0.28 / np.sqrt(0.0928))
                self.assertLessEqual(abs(ctl.pose[0]), 0.0016)
                self.assertLessEqual(abs(ctl.pose[2]), 0.0055 + 1.0e-12)

    def test_station_and_heights(self):
        for x0, x1, ratio in [(-0.04, 0.12, 0.25), (-0.12, 0.04, 0.75)]:
            a, perp, peak = ml.profile(x0, 0.0, x1, 0.12, 0.12)
            self.assertAlmostEqual(a, ratio)
            self.assertAlmostEqual(perp, (1.0 - ratio) * 0.096)
            self.assertAlmostEqual(peak, 0.21)
            y = ml.stroke(np.arange(101) / 100.0, 0.0, 0.12, a, peak)
            self.assertEqual(y.argmax(), int(30 + 40 * ratio))
            self.assertAlmostEqual(y[0], 0.0)
            self.assertAlmostEqual(y[-1], 0.12)
