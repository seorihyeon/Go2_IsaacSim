"""Hand-computed forecast and alignment checks, no Isaac installation needed."""

import unittest
import numpy as np
from arx import Model, forecasts


class TestARX(unittest.TestCase):
    def example(self):
        # Two nominal phases (10,20), two histories. y and u in native units.
        return Model(
            np.array([[10.0], [20.0]]),
            np.ones(1),
            np.ones(1),
            np.array([[[0.5], [0.25], [2.0], [0.5]], [[0.25], [0.0], [1.0], [0.0]]]),
            2,
            0.1,
            True,
        )

    def test_recursive(self):
        m = self.example()
        # Phase 0: z=[4,2], u=[3,1] -> 9. Phase 1: .25*9-1 = 1.25.
        y = np.array([[22.0], [14.0]])
        u = np.array([[1.0], [3.0], [-1.0]])
        pred = m.predict(0, y, u[:1], u[1:])
        np.testing.assert_allclose(pred, [[29.0], [11.25]])
        inp = np.vstack([[999.0], u])
        states = np.vstack([[999.0], y, [-100.0], [0.0]])
        out = forecasts(m, inp, states, np.array([2]), 2)
        np.testing.assert_allclose(out[0], [[29.0], [11.25]])
        states[3:] = 99999
        np.testing.assert_array_equal(out, forecasts(m, inp, states, np.array([2]), 2))

    def test_bad_history(self):
        with self.assertRaises(ValueError):
            self.example().predict(1, [[2.0]], [[0.0]], [[1.0]])
        with self.assertRaises(ValueError):
            self.example().predict(-1, [[2.0], [1.0]], [[0.0]], [[1.0]])


if __name__ == "__main__":
    unittest.main()
