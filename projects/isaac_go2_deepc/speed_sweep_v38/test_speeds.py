"""Analytic speed checks plus one-to-one regression on v37 history."""

import unittest
from speed_trot import SpeedTrot, PreviewTrot, V37, V36, evaluate
import sys, json
import numpy as np

_original = sys.path.copy()
sys.path.insert(0, str(V36))
import judge

sys.path[:] = _original


class SpeedStudy(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        m = json.loads(next((V37 / "main").glob("*scene.json")).read_text())
        cls.model = m["mass"], m["lo"], m["hi"]

    def test_command_and_preview(self):
        for v, desired, forward, nominal_x in [
            (10, 0.1, 0.02, 0.2210),
            (20, 0.2, 0.04, 0.2486),
            (30, 0.3, 0.06, 0.2762),
            (40, 0.4, 0.08, 0.3038),
        ]:
            c = SpeedTrot(*self.model, 7, 0, v)
            base = np.array([0.0, 0.0, 0.32, 0.0, 0.0, 0.0, 1.0])
            f = np.array(
                [
                    [0.13, 0.16, 0.092],
                    [0.13, -0.16, 0.092],
                    [-0.23, 0.16, 0.022],
                    [-0.23, -0.16, 0.022],
                ]
            )
            # t = 1.05 s, FL and RR lift, zero trim. Predicted FL X is
            # .1934 + v*(.152 s swing + .124 s half stance).
            out, _ = c.control(
                610,
                1.05,
                10.0,
                base,
                np.zeros(6),
                np.zeros((4, 3)),
                np.zeros((4, 3)),
                f,
                np.zeros((4, 5)),
                False,
                np.zeros(12),
            )
            self.assertAlmostEqual(out["command"], desired)
            self.assertAlmostEqual(c.preview[0][2], forward)
            self.assertAlmostEqual(c.events[0][4], nominal_x)
            self.assertAlmostEqual(c.events[1][4], nominal_x - 0.3868)
            self.assertAlmostEqual(c.trim, 0.008 * desired)
            # In flat stance FL has phase 0.5 and multiplier
            # .4 * (.31 - .5) = -.076 s. Match actual and commanded speed.
            flat = SpeedTrot(*self.model, 7, 0, v)
            base[0] = -1.0
            cmd, _ = flat.control(
                600,
                1.0,
                10.0,
                base,
                np.array([desired, 0.0, 0.0, 0.0, 0.0, 0.0]),
                np.zeros((4, 3)),
                np.zeros((4, 3)),
                f,
                np.zeros((4, 5)),
                False,
                np.zeros(12),
            )
            self.assertAlmostEqual(cmd["target"][0, 0], -0.076 * desired)

    def test_projected_reach(self):
        # Ground under the hip. Land 12 cm behind its initial projection.
        # End of stance is 0.4 s later. At 0.1 m/s the length is
        # hypot(.16,.298)=.338 m; at .4 it is hypot(.28,.298)=.409 m.
        x = np.array([-0.8066, -0.8066, -1.1934, -1.1934])
        feet = np.column_stack((x, np.zeros(4), np.full(4, 0.022)))
        g = SpeedTrot(*self.model, 7, 0, 10).flight
        for speed, expected in ((0.1, True), (0.4, False)):
            safe, _, _ = evaluate(-1.0, feet, x - 0.12, g, np.zeros((1, 3)), speed)
            self.assertTrue(np.all(safe[0, :, 8] == expected))

    def test_reference(self):
        for h, a, d in [(5, 3, 96), (6, 6, 108), (7, 0, 100), (14, 5, 104)]:
            p = V37 / "main" / str(a) / f"up_{h:02}_50_{d:03}_+00.npz"
            with np.load(p) as f:
                z = dict(f)
            b, feet, stop, _ = judge.load(p)
            args = (*self.model, h, a)
            old = PreviewTrot(*args)
            new = SpeedTrot(*args, 50)
            for k in range(399, len(b)):
                base = z["links"][k - 1, 0].copy()
                base[1] -= 4 * h
                seq = (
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
                prior, lp = old.control(*seq)
                current, lc = new.control(*seq)
                for name in ("command", "target", "tau", "ref", "nominal"):
                    self.assertTrue(
                        np.array_equal(prior[name], current[name]), (h, name, k)
                    )
                self.assertTrue(np.array_equal(lp, lc))
                self.assertTrue(np.array_equal(old.trace, new.trace))
                self.assertTrue(np.array_equal(old.pose, new.pose))
            self.assertTrue(np.array_equal(old.preview, new.preview))
            self.assertTrue(np.array_equal(old.events, new.events))


if __name__ == "__main__":
    unittest.main()
