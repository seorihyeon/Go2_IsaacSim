"""Install a swing-only profile in this process. No edit to the v23 gait module on disk."""

import numpy as np
import gait

PROFILES = ("sine", "hold20", "hold40", "box40")
original = gait.trajectory


def install(profile):
    if profile not in PROFILES:
        raise ValueError(profile)
    gait.LIFT = 0.12
    if profile == "sine":
        gait.trajectory = original
        return
    rise = 0.4 if profile == "hold20" else 0.3

    def swing(elapsed, speed, duration, offset):
        foot, support, cmd, stride, gain = original(elapsed, speed, duration, offset)
        phase = (gait.PHASE + offset + elapsed / gait.PERIOD) % 1.0
        s = np.clip((phase - gait.DUTY) / (1 - gait.DUTY), 0.0, 1.0)
        # Same cosine half-waves as the baseline, shortened around a flat top.
        u = np.minimum(1.0, np.minimum(s, 1.0 - s) / rise)
        foot[:, 2] = gait.NEUTRAL[:, 2] + 0.12 * gain * np.sin(np.pi * 0.5 * u) ** 2
        if profile == "box40":
            # Only redistribute nominal forward displacement. The original stride
            # still drives the unchanged speed and steering corrections.
            forward = gait.smooth((s - rise) / (1.0 - 2.0 * rise))
            foot[:, 0] += speed * gain * gait.PERIOD * (forward - gait.smooth(s))
        return foot, support, cmd, stride, gain

    gait.trajectory = swing
