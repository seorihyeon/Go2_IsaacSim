"""Shared scalar stopping excursion rule, independent of runtime geometry."""
import math

def maximum_excursion(points,anchor):
    return max((math.hypot(x-anchor[0],y-anchor[1]) for x,y in points),default=0.)

def final_zero_excursion(physics):
    index=len(physics)-1
    while index>=0 and all(physics[index][key]==0 for key in ['applied_vx','applied_vy','applied_wz']):index-=1
    origin=physics[max(0,index)]
    maximum=maximum_excursion(((r['x'],r['y']) for r in physics[index+1:]),(origin['x'],origin['y']))
    return maximum,physics[-1]['t']-origin['t']
