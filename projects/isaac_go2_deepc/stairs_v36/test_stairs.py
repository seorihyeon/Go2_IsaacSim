import json, sys, unittest
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path[:0] = [str(ROOT.parent / v) for v in ("classical_walk_v23", "foot_id_v27")]
import judge
from stairs import StairTrot, TerrainTrot, Flight, V35, clearance, plan


def sample_controller():
    return StairTrot(15.019, np.full((4, 3), -4.0), np.full((4, 3), 4.0), 10, 6)


class UnitStairs(unittest.TestCase):
    def test_terrain(self):
        g = Flight(10)
        np.testing.assert_allclose(g.edges, [0, 0.28, 0.56, 0.84, 1.12])
        np.testing.assert_allclose(
            g.height([-0.1, 0.0, 0.279, 0.28, 0.43, 0.62, 0.93, 1.16, 2.1]),
            [0.0, 0.1, 0.1, 0.2, 0.2, 0.3, 0.4, 0.5, 0.5],
        )
        np.testing.assert_allclose(g.distance([0.26, 0.30, 1.14]), [0.02, 0.02, 0.02])
        # At x=.28 the chord has risen by 25 mm. The 75 mm excess
        # projects to 75 * 0.20/sqrt(.20**2+.10**2) mm.
        a, normal, c = clearance(0.23, 0.1, 0.43, 0.2, g)
        np.testing.assert_allclose(
            [a, normal, c], [0.25, 0.075 * 2 / np.sqrt(5), 2 / np.sqrt(5)]
        )

    def test_two_edges_and_foot_margin(self):
        g = Flight(10)
        feet = np.array(
            [
                [0.10, 0.16, 0.122],
                [0.10, -0.16, 0.122],
                [-0.25, 0.16, 0.022],
                [-0.25, -0.16, 0.022],
            ]
        )
        nominal = np.array([0.30, 0.26, -0.1, -0.1])
        _, _, _, choice, info = plan(-0.04, feet, nominal, g)
        x, z = info[0][np.arange(4), choice], info[1][np.arange(4), choice]
        self.assertTrue(all(abs(x[:2] - 0.28) >= 0.045))
        np.testing.assert_allclose(
            z, np.where(x >= 0.28, 0.2, np.where(x >= 0, 0.1, 0.0))
        )
        self.assertTrue(np.allclose(info[1][0, [0, 16]], [0.1, 0.2]))

    def test_support_at_different_levels(self):
        c = sample_controller()
        p = np.array(
            [
                [0.40, 0.0, 0.222],
                [0.19, 0.0, 0.122],
                [0.09, 0.0, 0.122],
                [-0.10, 0.0, 0.022],
            ]
        )
        f = np.zeros((4, 5))
        f[0, 1] = f[1, 0] = f[2, 0] = 5.0
        for _ in range(3):
            c.contacts(p, f)
        self.assertFalse(c.passed.any())
        c.contacts(p, f)
        np.testing.assert_equal(c.passed.sum(axis=1), [2, 1, 1, 0])
        np.testing.assert_equal(c.split, [True, False, False, False, False])
        self.assertFalse(c.reached.any())
        c.contacts(p, f * 0)
        np.testing.assert_equal(c.passed.sum(axis=1), [2, 1, 1, 0])
        p[1] = [0.33, 0.0, 0.222]
        f[1] = [0.0, 7.0, 0.0, 0.0, 0.0]
        for _ in range(4):
            c.contacts(p, f)
        np.testing.assert_equal(c.split, [True, True, False, False, False])

    def test_load_gate_for_second_edge(self):
        feet = np.array(
            [
                [0.50, 0.16, 0.222],
                [0.54, -0.16, 0.222],
                [0.13, 0.16, 0.122],
                [0.17, -0.16, 0.122],
            ]
        )
        base = np.array([0.39, 0.0, 0.46, 0.0, 0.0, 0.0, 1.0])
        for levels, want in [([2, 2, 1, 1], 3), ([2, 1, 1, 1], -1), ([2, 2, 1, 2], -1)]:
            c = sample_controller()
            c.passed[:] = np.array(levels)[:, None] > np.arange(5)
            c.update(
                450,
                base,
                feet,
                np.zeros((4, 5)),
                np.array([0.625, 0.125, 0.125, 0.625]),
                False,
            )
            self.assertEqual(c.events[1][7], 0.2)
            self.assertEqual(c.leg, want)
            if want == 3:
                self.assertAlmostEqual(c.top, 0.20)


class SingleStepRegression(unittest.TestCase):
    def test_v35_replay(self):
        meta = json.loads(next((V35 / "main").glob("*_scene.json")).read_text())
        for h, d, a in [(15, 104, 1), (11, 100, 0), (14, 96, 5)]:
            p = V35 / "main" / str(a) / f"up_{h}_50_{d:03}_+00.npz"
            with np.load(p) as source:
                z = dict(source)
            b, f, stop, _ = judge.load(p)
            args = (meta["mass"], meta["lo"], meta["hi"], h, a)
            before = TerrainTrot(*args)
            after = StairTrot(*args, count=1)
            for k in range(400, len(b)):
                base = z["links"][k - 1, 0].copy()
                base[1] -= 4 * h
                t = (k - 400) * 0.005
                seq = (
                    k,
                    t,
                    (stop - 400) * 0.005 if k >= stop else 12.0,
                    base,
                    z["vel"][k],
                    z["q"][k],
                    z["qd"][k],
                    f[k - 1],
                )
                tail = (k >= stop, z["u"][k])
                force = z["step_force"][k, :, 2]
                u, _ = before.control(*seq, force, *tail)
                v, _ = after.control(*seq, force[:, None], *tail)
                for key in ("tau", "target", "ref"):
                    self.assertTrue(np.array_equal(u[key], v[key]), (k, key))
                self.assertTrue(np.array_equal(before.trace, after.trace))
                self.assertTrue(np.array_equal(before.reached, after.reached))


if __name__ == "__main__":
    unittest.main()
