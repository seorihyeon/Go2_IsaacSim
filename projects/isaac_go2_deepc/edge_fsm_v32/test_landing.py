import sys, unittest
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "classical_walk_v23"))
from landing import LandingFSM, Stage, command, centres, predict, needs_crossing


class Nominal:
    trim = 0.
    def nominal(self, t, speed, duration, offset, base, vel):
        foot = np.zeros((4,3))
        foot[2:,0] = .05
        return foot


class TestLanding(unittest.TestCase):
    def setUp(self):
        self.base = np.array([.12, 0., .33, 0., 0., 0., 1.])
        self.vel = np.zeros(6)
        self.fsm = LandingFSM(11, 4)
        self.xyz = np.array([[.10, .1, .132], [.18, -.1, .132], [-.2, .1, .022], [-.2, -.1, .022]])
        self.load = np.array([5., 5., 80., 80.])

    def tick(self, k, stop=False):
        return self.fsm.step(k * .005, self.xyz, self.load, stop, Nominal(), 10., self.base, self.vel)

    def test_contact(self):
        for i in range(3):
            self.tick(i)
        self.load[1] = 4.99
        self.tick(3)
        self.assertEqual(self.fsm.state, Stage.FRONT)
        self.load[1] = 5
        self.xyz[1,0] = .022
        for i in range(4, 9):
            self.tick(i)
        self.xyz[1,0] = .023
        for i in range(9,12):
            self.tick(i)
        self.assertEqual(self.fsm.state, Stage.FRONT)
        self.tick(12)
        self.assertEqual(self.fsm.state, Stage.SPLIT)
        # RL swing started at tick 10, so that swing must remain unmodified.
        for i in range(13,50):
            np.testing.assert_array_equal(self.tick(i), [0, 0])
        # RR finishes its forward move at (.62 + .38*.70)*80 = 70.88 ticks.
        for i in range(50,72):
            x = self.tick(i)
        self.assertEqual(self.fsm.state, Stage.HIND)
        np.testing.assert_allclose(x, [0,.04])

    def test_stance_and_release(self):
        for i in range(40):
            x = self.tick(i)
        np.testing.assert_allclose(x, [.04,0])
        self.xyz[2] = [.05,.1,.132]
        for i in range(40,90):
            x = self.tick(i)
            self.assertAlmostEqual(x[0], .04)
        np.testing.assert_allclose(x, [.04,.04])
        self.xyz[3] = [.04,-.1,.132]
        for i in range(90,125):
            x = self.tick(i)
        self.assertEqual(self.fsm.state, Stage.RESUME)
        np.testing.assert_allclose(x, [0,.04])
        for i in range(125,160):
            x = self.tick(i)
        np.testing.assert_allclose(x, [0,0])

    def test_end(self):
        for i in range(90):
            self.tick(i)
        np.testing.assert_allclose(self.tick(90,True), [.04,.04])
        np.testing.assert_allclose(self.tick(121,True), [0,0])

    def test_axes(self):
        a = np.arange(12,dtype=float)
        expected = [[0,1,2],[3,4,5],[16,7,8],[49,10,11]]
        np.testing.assert_allclose(command(a,[.01,.04])*1000, expected)
        np.testing.assert_array_equal(a,np.arange(12))
        np.testing.assert_allclose(centres(np.array([[1,0,0,0,0,1,0]])), [[1.002,0,0]])

    def test_flat_and_zero(self):
        for h,cm in [(0,6),(11,0)]:
            self.fsm = LandingFSM(h,cm)
            for i in range(100):
                np.testing.assert_array_equal(self.tick(i), [0,0])


    def test_boundary(self):
        self.assertTrue(needs_crossing(-.1,-.04,.04))
        self.assertFalse(needs_crossing(-.1,-.04001,.04))
        self.assertTrue(needs_crossing(-.1,.02199,.04))
        self.assertFalse(needs_crossing(-.1,.022,.04))
        self.assertFalse(needs_crossing(.022,-.02,.04))
        self.assertFalse(needs_crossing(-.1,.01,-.03))

    def test_forecast(self):
        self.vel[0] = .2
        x, factor = predict(Nominal(),.05,10,self.base,self.vel,2,.625)
        self.assertAlmostEqual(x,.0066)  # .12 + .15*.2 + .05 - .1934
        self.assertEqual(factor,1.)
        self.base[5:] = np.sqrt(.5)  # 90 degrees yaw: world x = -body y
        x, factor = predict(Nominal(),.05,10,self.base,self.vel,3,.625)
        self.assertAlmostEqual(x,.1965)
        self.assertAlmostEqual(factor,0.)

    def test_one_swing(self):
        self.base[0] = .10  # x = -.0434, cannot reach
        for k in range(11):
            self.tick(k)
        self.base[0] = .12
        for k in range(11,80):
            x = self.tick(k)
        np.testing.assert_allclose(x,[0,.04])
        self.base[0] = .18  # x = .0366, clears without assistance
        for k in range(80,160):
            x = self.tick(k)
        np.testing.assert_array_equal(x,[0,0])

    def test_use_velocity(self):
        self.base[0] = .077  # predicted .077 - .1434 + .03 = -.0364
        self.vel[0] = .2
        for k in range(40):
            x = self.tick(k)
        np.testing.assert_allclose(x,[.04,0])
