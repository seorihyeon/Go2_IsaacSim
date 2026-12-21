"""API boundaries, plus torque parity on a full archived step ascent."""

import unittest, json
import numpy as np
from foot_control import FootTrot, resolve, gait, LEGS, V26

SCENE = json.loads((V26 / "box40" / "up_scene.json").read_text())


def controller():
    return FootTrot(SCENE["mass"], SCENE["lo"], SCENE["hi"])


class TestFeet(unittest.TestCase):
    def setUp(self):
        self.c = controller()
        self.args = (
            0.0,
            0.5,
            10.0,
            0.0,
            np.array([0.0, 0.0, 0.32, 0.0, 0.0, 0.0, 1.0]),
            np.zeros(6),
            gait.ik(gait.NEUTRAL),
            np.zeros((4, 3)),
        )
        self.stand = np.array(
            [[0, 0.116, -0.298], [0, -0.116, -0.298], [0, 0.116, -0.298], [0, -0.116, -0.298]]
        )

    def test_absolute_and_offset(self):
        for i, leg in enumerate(["FL", "FR", "RL", "RR"]):
            xyz = self.stand[i] + [0.004, 0.001, 0.005]
            expected = self.stand.copy()
            expected[i] = xyz
            for kw in [
                dict(targets={leg: xyz}),
                dict(offsets={leg: [0.004, 0.001, 0.005]}),
                dict(targets=expected),
                dict(offsets=expected - self.stand),
            ]:
                c = controller()
                out = c.step(*self.args, **kw)
                np.testing.assert_allclose(out["target"], expected, atol=1e-12)
                np.testing.assert_allclose(gait.fk_jacobian(out["ref"])[0], expected, atol=1e-12)
                np.testing.assert_allclose(c.step(*self.args)["target"], self.stand, atol=1e-12)
        self.assertEqual(LEGS, ("FL", "FR", "RL", "RR"))

    def test_not_sticky_and_invalid(self):
        args = (1.1, *self.args[1:])
        before = self.c.last.copy()
        self.c.nominal(*args[:6])
        for kw in [
            dict(offsets={"X": [1, 2, 3]}),
            dict(offsets=np.zeros(3)),
            dict(targets={"FR": 0.2}),
            dict(targets={"FL": [0, 0, np.nan]}),
            dict(targets={}, offsets={}),
            dict(targets={"RL": [0, 0.1, -1.0]}),
            dict(targets={"RL": [0, 0.1, -0.045]}),
        ]:
            with self.assertRaises(ValueError):
                self.c.step(*args, **kw)
            np.testing.assert_array_equal(self.c.last, before)
            self.assertEqual(self.c.trim, 0)
        xyz = self.c.nominal(*args[:6])
        altered = resolve(xyz, offsets={"FR": [0.001, 0, 0]})
        self.assertAlmostEqual(altered[1, 0] - xyz[1, 0], 0.001)
        np.testing.assert_array_equal(self.c.step(*args)["target"], xyz)

    def test_recorded_step(self):
        z = np.load(V26 / "box40" / "raw" / "up_10_50_100_+00.npz")
        stop = int(z["stop"])
        links, q, qd, v, tau = [z[a] for a in ["links", "q", "qd", "vel", "tau"]]
        for k in range(1, len(links)):
            base = links[k - 1, 0].copy()
            base[1] -= 40.0
            out = self.c.step(
                (k - 400) * 0.005,
                0.5,
                10.0 if k < stop else (stop - 400) * 0.005,
                0.0,
                base,
                v[k],
                q[k],
                qd[k],
            )
            if k > 1:
                np.testing.assert_allclose(out["tau"], tau[k], rtol=0, atol=1e-5)
        z.close()


if __name__ == "__main__":
    unittest.main()
