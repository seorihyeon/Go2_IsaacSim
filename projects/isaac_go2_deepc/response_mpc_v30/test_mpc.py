import unittest
import numpy as np
from kernel import reflect, collapse, Bank
from measured import ResponseMPC
from bench import frontier
from controller import ContactMPC


class ModelTests(unittest.TestCase):
    def test_symmetry(self):
        slopes = np.zeros((1, 5, 16))
        slopes[0, 0, [0, 1, 2, 6, 12, 13, 15]] = [2, 4, 5, 6, 7, 8, 9]
        force = np.arange(8).reshape(1, 4, 2)
        sample = np.array([18]), np.array([1]), force, slopes
        mirrored = reflect(*sample)
        p, j, f, s = mirrored
        self.assertEqual((p.item(), j.item()), (8, 4))
        np.testing.assert_array_equal(f[0], [[2, 3], [0, 1], [6, 7], [4, 5]])
        np.testing.assert_array_equal(s[0, 0], [0, 0, 0, -2, 4, -5, 0, 0, 0, -6, 0, 0, 7, -8, 0, -9])
        for actual, expected in zip(reflect(*mirrored), sample):
            np.testing.assert_array_equal(actual, expected)

    def test_constant_move(self):
        B = np.zeros((20, 60, 80))
        B[1, [1, 13, 25], 43] = [2, 8, 4]
        B[1, 24, 43] = 12.0
        g = collapse(B)
        self.assertEqual(g[1, 1, 2, 11], 7.0)
        self.assertEqual(g[1, 0, 2, 11], 4.0)
        self.assertEqual(np.count_nonzero(g), 2)

    def test_short_force_response_and_fallback(self):
        B = np.zeros((20, 60, 80))
        B[0, 2, 14] = 6.0
        slopes = np.zeros((1, 5, 16))
        slopes[0, :, 2] = 9
        f = np.zeros((4, 2))
        f[0, 1] = 10
        bank = Bank(B, np.array([0]), np.array([2]), f[None], slopes)
        gain, mix = bank.update(0, f)
        self.assertAlmostEqual(gain[2, 0, 2], 3.0)
        self.assertAlmostEqual(gain[2, 0, 14], 2.0)
        self.assertAlmostEqual(mix[2, 0], 1 / 3)
        f2 = f.copy()
        f2[1, 1] = 45
        altered, _ = bank.update(0, f2)
        w = np.exp(-0.5)
        self.assertAlmostEqual(altered[2, 0, 2], 9 * w / (w + 2))
        self.assertAlmostEqual(altered[2, 4, 2], 3.0)
        f2[1, 1] = 0
        f2[0, 1] = 4.999
        self.assertAlmostEqual(bank.update(0, f2)[0][2, 4, 2], 1.0)
        f2[0, 1] = 5.0
        f2[0, 0] = -5.0
        self.assertAlmostEqual(bank.update(0, f2)[0][2, 4, 2], 0.9 / 2.1)
        self.assertTrue((bank.update(5, f)[0] == 0).all())
        self.assertGreater(bank.update(19, f)[0][2, 0, 2], 0)

    def test_replay(self):
        from plan import V28

        m = ResponseMPC()
        old = ContactMPC()
        with np.load(V28 / "zero/raw/up_10_50_100_+00.npz") as z:
            a, b, c, d = z["links"], z["vel"], z["q"], z["normal"]
        us = []
        legacy = []
        for j, k in enumerate(range(600, 960, 4)):
            args = (j, a[k - 1, 0, 3:], b[k], c[k], d[k - 3 : k + 1].astype(float).mean(0))
            us.append(m.step(*args))
            legacy.append(old.step(*args))
        self.assertTrue(np.all(np.array(us)[:65] == 0))
        self.assertGreater(np.max(np.abs(np.array(us) - legacy)), 0.01)
        self.assertLessEqual(np.max(np.abs(np.diff(us, axis=0))), 1.0000001)

    def test_frontier(self):
        self.assertEqual(
            frontier([dict(cm=i, straight=n) for i, n in enumerate([5, 5, 4, 5, 4, 1, 0])]),
            dict(through=1, highest_all=3, highest_any=5, total=19),
        )


if __name__ == "__main__":
    unittest.main()
