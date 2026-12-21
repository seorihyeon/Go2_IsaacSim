"""Free destination navigation and separately labelled waypoint-guided gate test."""
from layout import GOAL,START
MISSIONS=['room','chair_gate','gate_aligned']

def goals(mission):
    assert mission in MISSIONS
    if mission=='room':return [GOAL]
    if mission=='gate_aligned':return [[4.8,.625]]
    return [[1.8,.625],[4.6,.625],GOAL]

def start(mission):
    assert mission in MISSIONS
    return [1.8,.625] if mission=='gate_aligned' else START
