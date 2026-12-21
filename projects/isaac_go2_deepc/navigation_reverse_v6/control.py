"""Mode-specific command contract. Baseline preserves v4 shaping exactly."""
import math,json
from pathlib import Path
CONTRACT=json.loads((Path(__file__).resolve().parent/'controller_contract.json').read_text())

MODES = ['original','existing','preference','reverse']

def shape(raw, mode):
    assert mode in MODES
    x, y, w = map(float, raw)
    assert all(math.isfinite(v) for v in (x, y, w))
    x = max(-CONTRACT['original_reverse'] if mode=='original' else -CONTRACT['reverse'], min(CONTRACT['forward'], x))
    y = max(-CONTRACT['lateral'],min(CONTRACT['lateral'],y))
    if abs(w) > CONTRACT['yaw']:
        ratio = CONTRACT['yaw'] / abs(w)
        x *= ratio; y *= ratio; w *= ratio
    if math.hypot(x, y) > CONTRACT['planar_norm']:
        ratio = CONTRACT['planar_norm'] / math.hypot(x, y)
        x *= ratio; y *= ratio
    return [x, y, w]
