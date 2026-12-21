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


SWING_S = gait.PERIOD * (1 - gait.DUTY)
LAG_S = .025
MARGIN_M = .010
DELAY_S = .010


def timing_delta(s, step_m):
    """Shift only the box40 horizontal stroke and the added endpoint ramp."""
    if s <= .30 or s >= .70:
        return 0.
    start = .30 + DELAY_S / SWING_S
    return step_m * (gait.smooth((s-start)/(.70-start)) - gait.smooth((s-.30)/.40))


def edge_forecast(ctl, t, duration, base, vel, i, phase, foot, start, end):
    """Causal estimate of bottom height as the leading point reaches x=0."""
    if foot[0] >= 0:
        return -1., 0.
    ticks = round((1.-phase)*gait.PERIOD/gait.DT)
    q = base[3:6].astype(float)
    rotation = np.eye(3) + 2*np.cross(q, np.cross(q,np.eye(3))+base[6]*np.eye(3))
    point = foot[[0,2]].astype(float)
    alpha = 1 - np.exp(-gait.DT/LAG_S)
    for tick in range(1,ticks+1):
        dt = tick*gait.DT
        p = ctl.nominal(t+dt,.50,duration,0.,base,vel)[i]+gait.HIP[i]
        s = (phase+dt/gait.PERIOD-gait.DUTY)/(1-gait.DUTY)
        p[0] += start+(end-start)*gait.smooth((s-.30)/.40)
        goal = (p @ rotation)[[0,2]] + [float(base[0])+float(vel[0])*dt, base[2]]
        nxt = point + alpha*(goal-point)
        if nxt[0] >= -gait.RADIUS and nxt[0] > point[0]:
            f = max(0., (-gait.RADIUS-point[0])/(nxt[0]-point[0]))
            return (tick-1+f)*gait.DT, point[1]+f*(nxt[1]-point[1])-gait.RADIUS
        point = nxt
    return -1., 0.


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
        self.delayed = np.zeros(2,dtype=bool)
        self.timing = np.zeros(2)
        self.forecasts = []

    def step(self, t, foot, fz, stopped, ctl, duration, base, vel):
        if stopped:
            if self.halt is None:
                self.halt = t, self.x.copy(), self.timing.copy()
            when, initial, timing = self.halt
            self.timing = timing * (1 - gait.smooth((t-when)/SWING_S))
            self.x = initial * (1 - gait.smooth((t - when) / (gait.PERIOD * (1 - gait.DUTY))))
            return self.x + self.timing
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
                self.delayed[leg] = False
                self.start[leg] = self.end[leg]
                enabled = self.state in (Stage.SPLIT, Stage.HIND) and not self.above[leg]
                self.end[leg] = 0.0
                if enabled:
                    self.state = Stage.HIND
                    i = leg + 2
                    x, cosine = predict(ctl, t, duration, base, vel, i, phase[leg])
                    if needs_crossing(foot[i, 0], x, cosine * self.advance):
                        self.end[leg] = self.advance
                    dt, bottom = edge_forecast(ctl,t,duration,base,vel,i,phase[leg],
                                               foot[i],self.start[leg],self.end[leg])
                    self.delayed[leg] = dt >= 0 and bottom < self.top + MARGIN_M
                    self.forecasts.append((dt,bottom,float(self.delayed[leg])))
                    self.events.append((round(t / gait.DT) + 400, i, foot[i, 0],
                                        x, cosine, self.end[leg], ctl.trim))
            self.timing[leg] = 0.
            if swing[leg]:
                s = (phase[leg] - gait.DUTY) / (1 - gait.DUTY)
                if self.delayed[leg]:
                    gain = gait.smooth(min(t,duration-t)/.8)
                    self.timing[leg] = timing_delta(s,.50*gain*gait.PERIOD+self.end[leg]-self.start[leg])
                a = gait.smooth((s - 0.30) / 0.40)
                self.x[leg] = self.start[leg] + a * (self.end[leg] - self.start[leg])
            else:
                self.x[leg] = self.end[leg]
        self.swing = swing
        return self.x + self.timing


def centres(links):
    feet = links.astype(float)
    q = feet[:, 3:6]
    c = np.array([gait.TOE_X, 0., 0.])
    return feet[:, :3] + c + 2 * np.cross(q, np.cross(q, c) + feet[:, 6:7] * c)


def command(mpc_mm, extra_m):
    offsets = mpc_mm.reshape(4, 3) * 0.001
    offsets[2:, 0] += extra_m
    return offsets
