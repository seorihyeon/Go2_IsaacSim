import sys
from pathlib import Path
import unittest
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path[:0] = [str(ROOT.parent / v) for v in ("classical_walk_v23", "foot_id_v27")]
import gait
from foot_control import FootTrot
import landing as ml


class Planning(unittest.TestCase):
    def test_focchi(self):
        # 16 cm horizontal, 12 cm vertical. Obstacle at 1/4.
        # 9 cm excess vertical; cosine 4/5 gives 7.2 cm.
        np.testing.assert_allclose(
            ml.clearance(-0.04, 0.0, 0.12, 0.12, 0.12), [0.25, 0.072, 0.8]
        )
        np.testing.assert_allclose(
            ml.clearance(-0.16, 0.0, -0.10, 0.0, 0.12), [0.5, 0.0, 1.0]
        )
        a, y, peak = ml.profile(-0.04, 0.0, 0.12, 0.12, 0.12)
        np.testing.assert_allclose(
            ml.stroke(np.array([0.0, 0.4, 1.0]), 0.0, 0.12, a, peak),
            [0.0, 0.21, 0.12],
            atol=1.0e-12,
        )

    def test_product(self):
        counts = np.array([[15, 15, 15, 0], [9, 9, 9, 9], [8, 8, 8, 8]])
        self.assertEqual(ml.select_pose(counts, np.zeros((3, 3)), np.zeros(3)), 1)

    def test_safe_patch(self):
        feet = np.array([[-0.16, 0.0, 0.022]] * 2 + [[-0.55, 0.0, 0.022]] * 2)
        nom = np.array([0.035, 0.035, -0.35, -0.35])
        pose, n, before, choice, info = ml.plan(-0.3, feet, nom, 0.10)
        self.assertTrue((n > 0).all())
        np.testing.assert_allclose(
            info[0][np.arange(4), choice], [0.045, 0.045, -0.35, -0.35]
        )
        self.assertLess(pose[2], 0.0)
        self.assertGreater(pose[0], 0.0)

    def test_flat_control(self):
        lo = np.tile([-1.0472, -1.5708, -2.7227], (4, 1))
        hi = np.tile([1.0472, 3.4907, -0.83776], (4, 1))
        old = FootTrot(15.019, lo, hi)
        new = ml.TerrainTrot(15.019, lo, hi, 0, 6)
        q = gait.ik(gait.NEUTRAL)
        base = np.array([-0.1, 0.0, 0.32, 0.0, 0.0, 0.0, 1.0])
        action = np.arange(-6, 6)
        for k in range(640, 720):
            t = (k - 400) * 0.005
            args = (base, np.zeros(6), q, q * 0)
            ref = old.step(
                t, 0.50, 6.0, 0.0, *args, offsets=action.reshape(4, 3) * 0.001
            )
            actual, limited = new.control(
                k, t, 6.0, *args, gait.NEUTRAL, np.zeros(4), False, action
            )
            self.assertFalse(limited.any())
            np.testing.assert_array_equal(actual["tau"], ref["tau"])
