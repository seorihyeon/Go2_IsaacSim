"""Shared physical command bounds; no mode-specific actuator change."""
import math
MODES=['original','command','identified']
def shape(raw,mode):
    assert mode in MODES
    x,y,w=map(float,raw);assert all(math.isfinite(v) for v in [x,y,w])
    x=max(-.15,min(.30,x));y=max(-.20,min(.20,y));w=max(-.70,min(.70,w))
    scale=min(1.,.30/math.hypot(x,y)) if math.hypot(x,y) else 1.
    return [x*scale,y*scale,w]
