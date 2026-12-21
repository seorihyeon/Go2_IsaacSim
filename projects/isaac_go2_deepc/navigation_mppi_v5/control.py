"""Mode-specific command contract. Baseline preserves v4 shaping exactly."""
import math

MODES = ['baseline', 'mppi']

def shape(raw, mode):
    assert mode in MODES
    x, y, w = map(float, raw)
    assert all(math.isfinite(v) for v in (x, y, w))
    x = max(-.10, min(.30, x))
    y = 0. if mode == 'baseline' else max(-.20, min(.20, y))
    if abs(w) > .70:
        ratio = .70 / abs(w)
        x *= ratio; y *= ratio; w *= ratio
    if mode == 'mppi' and math.hypot(x, y) > .30:
        ratio = .30 / math.hypot(x, y)
        x *= ratio; y *= ratio
    return [x, y, w]
