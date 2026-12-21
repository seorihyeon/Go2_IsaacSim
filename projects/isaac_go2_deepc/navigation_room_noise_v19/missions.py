"""Free destination navigation and separately labelled waypoint-guided gate test."""
from layout import GOAL,START
MISSIONS=['room','chair_gate','gate_aligned','reverse_near','reverse_goal','lateral_goal']

def goals(mission):
    if mission=='reverse_near':return [[1.05,0.]]
    if mission=='reverse_goal':return [[.6,0.]]
    if mission=='lateral_goal':return [[.5,1.]]
    assert mission in MISSIONS
    if mission=='room':return [GOAL]
    if mission=='gate_aligned':return [[4.8,.625]]
    return [[1.8,.625],[4.6,.625],GOAL]

def start(mission):
    if mission in ['reverse_near','reverse_goal']:return [1.5,0.]
    if mission=='lateral_goal':return [.5,0.]
    assert mission in MISSIONS
    return [1.8,.625] if mission=='gate_aligned' else START
