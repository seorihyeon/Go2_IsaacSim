import unittest
import numpy as np
from design import actions
from matching import PRE, POST, cohort
from analyse import response, rotate, label


class PairTests(unittest.TestCase):
    def test_measure(self):
        # Hand calculation with a two-unit input and asymmetric responses.
        g, b = response(17.0, 9.0, 10.0, 2.0)
        self.assertEqual(g, 2.0)
        self.assertEqual(b, 1.5)
        self.assertEqual(response(9.0, 17.0, 10.0, 2.0), (-2.0, 1.5))

    def test_frames(self):
        q = np.array([0, 0, 1, 1]) / np.sqrt(2.0)
        np.testing.assert_allclose(rotate(q, np.array([2, 0, 1])), [0, 2, 1], atol=1.0e-12)
        np.testing.assert_allclose(rotate(q, np.array([2, 0, 1]), True), [0, -2, 1], atol=1.0e-12)

    def test_action(self):
        u = actions({0, 4, 11})
        self.assertEqual(u.shape, (8, 12))
        np.testing.assert_array_equal(u[0], np.zeros(12))
        np.testing.assert_array_equal(u[-1], np.zeros(12))
        self.assertEqual(np.count_nonzero(u), 6)
        for j, a in [(0, 1.0), (4, 2.0 / 3), (11, 1.0)]:
            self.assertEqual(set(u[:, j]), {-a, 0.0, a})

    def test_same_state(self):
        z = {name: np.zeros((12, 7)) for name in PRE + POST}
        z["inputs"] = np.zeros((12, 12))
        z["normal"][:, 0] = np.arange(12) % 3
        np.testing.assert_array_equal(cohort(z, 4), [0, 3, 6, 9])
        z["qd"][6, 3] = 1.0e-10
        np.testing.assert_array_equal(cohort(z, 4), [1, 4, 7, 10])
        z["pose"][10, -1] = 1.0e-10
        z["last"][2, 0] = 2.0
        self.assertIsNone(cohort(z, 4))
        z["qd"][6, 3] = 0.0
        z["normal"][6, -1] = 2.0
        np.testing.assert_array_equal(cohort(z, 4), [0, 3, 6, 9])

    def test_states(self):
        self.assertEqual(label(0, 4.999, 0), "free")
        self.assertEqual(label(0, 5, 0), "lower")
        self.assertEqual(label(0, 8, 5), "upper")
        self.assertEqual(label(-5, 30, 6), "edge")
        self.assertEqual(label(5, 0, 0), "edge")


if __name__ == "__main__":
    unittest.main()
