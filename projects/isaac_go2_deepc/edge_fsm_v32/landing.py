"""Single known upward edge at world x=0. Inputs are pre-step observations."""
from enum import IntEnum
import numpy as np
import gait


class Stage(IntEnum):
    WALK = 0
    APPROACH = 1
    FRONT = 2
    SPLIT = 3
    HIND = 4
    RESUME = 5


def predict(ctl, t, duration, base, vel, leg, phase):
    # Body position propagated at constant world vx, orientation frozen.
    dt = (1.0 - phase) * gait.PERIOD
    p = ctl.nominal(t + dt, 0.50, duration, 0.0, base, vel)[leg] + gait.HIP[leg]
    x, y, z, w = map(float, base[3:])
    row = np.array([1 - 2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)])
    return float(base[0]) + float(vel[0])*dt + row @ p, row[0]


def needs_crossing(current, predicted, forward):
    # The ball is not fully beyond x=0 and the shifted centre can reach the edge.
    return (current < gait.RADIUS and predicted < gait.RADIUS
            and forward > 0 and predicted + forward >= 0)


class LandingFSM:
    def __init__(self, height_cm, advance_cm):
        self.top = height_cm / 100
        self.advance = advance_cm / 100
        self.state = Stage.WALK
        self.count = np.zeros(4, dtype=int)
        self.both = 0
        self.above = np.zeros(2, dtype=bool)
        self.swing = np.zeros(2, dtype=bool)
        self.start = np.zeros(2)
        self.end = np.zeros(2)
        self.x = np.zeros(2)
        self.halt = None
        self.events = []

    def step(self, t, foot, fz, stopped, ctl, duration, base, vel):
        if stopped:
            if self.halt is None:
                self.halt = t, self.x.copy()
            when, initial = self.halt
            self.x = initial * (1 - gait.smooth((t - when) / (gait.PERIOD * (1 - gait.DUTY))))
            return self.x.copy()
        if self.top <= 0 or t < 0:
            return self.x.copy()
        on = ((foot[:, 0] > gait.RADIUS) &
              (np.abs(foot[:, 2] - gait.RADIUS - self.top) <= 0.015) & (fz >= 5.0))
        self.count = (self.count + 1) * on
        self.both = self.both + 1 if on[0] and on[1] else 0
        dwell = round(0.020 / gait.DT)
        if self.state == Stage.WALK and max(foot[:2, 0]) >= -0.20:
            self.state = Stage.APPROACH
        if self.state == Stage.APPROACH and (self.count[:2] >= dwell).any():
            self.state = Stage.FRONT
        if self.state == Stage.FRONT and self.both >= dwell:
            self.state = Stage.SPLIT
        self.above |= self.count[2:] >= dwell
        if self.state >= Stage.SPLIT and self.above.all():
            self.state = Stage.RESUME

        # Latch the endpoint only at lift-off. Keep the bias constant in stance.
        phase = (gait.PHASE[2:] + t / gait.PERIOD) % 1.0
        swing = phase >= gait.DUTY
        for leg in range(2):
            if swing[leg] and not self.swing[leg]:
                self.start[leg] = self.end[leg]
                enabled = self.state in (Stage.SPLIT, Stage.HIND) and not self.above[leg]
                self.end[leg] = 0.0
                if enabled:
                    self.state = Stage.HIND
                    i = leg + 2
                    x, cosine = predict(ctl, t, duration, base, vel, i, phase[leg])
                    if needs_crossing(foot[i, 0], x, cosine * self.advance):
                        self.end[leg] = self.advance
                    self.events.append((round(t / gait.DT) + 400, i, foot[i, 0],
                                        x, cosine, self.end[leg], ctl.trim))
            if swing[leg]:
                s = (phase[leg] - gait.DUTY) / (1 - gait.DUTY)
                a = gait.smooth((s - 0.30) / 0.40)
                self.x[leg] = self.start[leg] + a * (self.end[leg] - self.start[leg])
            else:
                self.x[leg] = self.end[leg]
        self.swing = swing
        return self.x.copy()


def centres(links):
    feet = links.astype(float)
    q = feet[:, 3:6]
    c = np.array([gait.TOE_X, 0., 0.])
    return feet[:, :3] + c + 2 * np.cross(q, np.cross(q, c) + feet[:, 6:7] * c)


def command(mpc_mm, extra_m):
    offsets = mpc_mm.reshape(4, 3) * 0.001
    offsets[2:, 0] += extra_m
    return offsets
