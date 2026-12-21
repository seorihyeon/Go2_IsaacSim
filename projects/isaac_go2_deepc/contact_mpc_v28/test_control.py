import unittest
import numpy as np
from experiment import ROOT, LIMIT, CASES
from features import Observer, history
from controller import ContactMPC, solve_box


class ControlTests(unittest.TestCase):
    def test_support(self):
        obs = Observer()
        q = np.zeros((4, 3))
        q[1, 2] = -np.pi
        # Fully extended 213 + 213 + 22 mm, folded 22 mm. Only first two carry load.
        forces = np.array([[0.0, 0, 5], [-70, 0, 15], [0, 0, 4.999], [0, 0, 0]])
        y = obs.measure([0, 0, 0, 1], np.zeros(6), q, forces)
        self.assertAlmostEqual(y[14], 128.5)
        np.testing.assert_array_equal(y[16:20], [1, 1, 0, 0])
        np.testing.assert_array_equal(y[20:24], [5, 15, 4.999, 0])
        np.testing.assert_array_equal(y[24:28], [0, -70, 0, 0])
        y = obs.measure([0, 0, 0, 1], np.array([0, 0, 0.25, 0, 0, 0]), q, forces * 0)
        self.assertAlmostEqual(y[14], 133.5)
        self.assertFalse(y[16:20].any())

    def test_box(self):
        # Unconstrained solution (2,-2,.125). Amplitude cap and 1/3 slew cap must both bind.
        x = solve_box(np.diag([1.0, 2.0, 1.0]), np.array([-2.0, 4.0, -0.125]), np.array([0.9, 0.0, 0.0]))
        np.testing.assert_allclose(x, [1.0, -1 / 3, 0.125], atol=1.0e-7)

        mirrored = solve_box(
            np.diag([1.0, 2.0, 1.0]), np.array([2.0, -4.0, 0.125]), np.array([-0.9, 0.0, 0.0])
        )
        np.testing.assert_allclose(mirrored, [-1.0, 1 / 3, -0.125], atol=1.0e-7)

    def test_causality_and_features(self):
        m = ContactMPC()
        for p in range(20):
            for i in range(1, 5):
                np.testing.assert_array_equal(m.B[p, i * 12 :, : 16 * i], 0.0)
        seq = m.mean[[18, 19, 0, 1]].copy()
        u = np.zeros((3, 12))
        np.testing.assert_array_equal(history(seq, u, 1, m.mean), 0.0)
        seq[-1, 14] += 18
        seq[-1, 16] += 1
        seq[-1, 24] -= 30
        u[1, 2] = 3
        x = history(seq, u, 1, m.mean)
        self.assertEqual(np.count_nonzero(x), 4)
        np.testing.assert_allclose(x[[107, 109, 117, 138]], [1.0, 1.0, -1.0, 1.0])
        for column in (107, 109, 117):
            self.assertGreater(np.linalg.norm(m.linear[1] @ m.A[1, column]), 1.0e-6)
        with self.assertRaises(ValueError):
            m.step(2, None, None, None, None)

    def test_transition_timing(self):
        m = ContactMPC()
        q = np.zeros((4, 3))
        q[:, 2] = -1.0
        f = np.zeros((4, 3))
        f[:, 2] = 36
        for j in range(25):
            f[1, 0] = -5 if j == 4 else -4.999
            action = m.step(j, [0.0, 0.0, 0.0, 1.0], np.zeros(6), q, f)
            self.assertEqual(m.info[1], int(4 <= j < 24))
            if j < 4:
                np.testing.assert_array_equal(action, 0.0)
        q[1, 2] = -1.6
        m.step(25, [0.0, 0.0, 0.0, 1.0], np.zeros(6), q, f)
        self.assertEqual(m.info[1], 1)
        m.step(26, [0.0, 0.0, 0.0, 1.0], np.zeros(6), q, f * 0)
        self.assertEqual(m.info[1], 0)

    def test_independent_sets(self):
        self.assertTrue(set(CASES["train"]).isdisjoint(CASES["hold"] + CASES["mpc"]))
        self.assertTrue(set(CASES["hold"]).isdisjoint(CASES["mpc"]))
        with np.load(ROOT / "model.npz") as z:
            self.assertEqual(len(z["counts"]), 38)
        self.assertEqual(list(LIMIT[:3]), [3, 2, 3])


if __name__ == "__main__":
    unittest.main()
