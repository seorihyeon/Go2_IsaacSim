"""Boundary checks using synthetic values, independent of the generated trial data."""
import math
from pathlib import Path
import recovery
from plan_audit import cross
from tracks import clearance
from report_outcomes import outcome_flags
from response_numpy import np,region
from configuration import parameters
def checks():
    recovery.test()
    ok={'state':'aborted','error_code':105,'ready':True}
    assert [recovery.should_replan(ok,k,i) for k,i in [(4,0),(5,0),(6,1),(5,2)]]==[False,True,True,False]
    assert not recovery.should_replan(dict(ok,error_code=208),9,0)
    assert 'required_movement_radius: 0.12' in parameters('refit')
    assert 'movement_time_allowance: 4.0' in parameters('refit')
    assert outcome_flags(True,True,.25)['strict25']
    assert not outcome_flags(True,True,.250001)['strict25']
    assert not outcome_flags(True,False,.10)['operational_success']
    assert not outcome_flags(False,True,.10)['operational_success']
    assert math.isclose(cross([[3,.2],[3.6,1.0]]),.6,abs_tol=1.e-10)
    assert cross([[3.4,0],[4,1]]) is None
    def fake(x,y,angle=0):
        return [{'x':x,'y':y,'yaw':angle}]
    # Half-size 0.5 by 0.25. Obstacle spans x=1.5 to 2.5 and y=-0.5 to 0.5.
    scene=dict(safety_bounds=[-.5,.5,-.25,.25],
        components=[dict(name='chair',center=[2.,0.,.4],size=[1.,1.,.2],collide=True)])
    for samples,expected in [(fake(.5,0),.5),(fake(.5,0,math.pi/2),.75),
                            (fake(.7,1.15),.5),(fake(1,0),0),(fake(2,0),0)]:
        gap,near=clearance(samples,scene)
        assert abs(gap[0]-expected)<1e-10 and near[0]=='chair'
    commands=np.array([[-.01,0,0],[-.011,0,0],[-.14,0,0],[-.15,.05,0],[-.15,.05,-.45],[.15,0,0]])
    assert region(commands,[-.14,.05,.45]).tolist()==[4,0,1,2,3,4]
    print('PASS: recovery, deployment limits, final error, route, clearance, region boundaries')
if __name__=='__main__':checks()
