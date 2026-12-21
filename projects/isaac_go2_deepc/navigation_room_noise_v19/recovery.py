"""Resubmit the same free goal only after the action server's no-progress abort."""
RADIUS_M=.12
TIME_ALLOWANCE_S=4.
STOP_TICKS=5
MAX_REPLANS=2
NO_PROGRESS=105
def should_replan(reply,stopped_ticks,replans):
    return (reply['state']=='aborted' and reply['error_code']==NO_PROGRESS and
            reply['ready'] and stopped_ticks>=STOP_TICKS and replans<MAX_REPLANS)
def test():
    r=dict(state='aborted',error_code=105,ready=True)
    assert not should_replan(r,4,0) and should_replan(r,5,0)
    assert should_replan(r,5,1) and not should_replan(r,5,2)
    for k,v in [('error_code',208),('state','succeeded'),('ready',False),('state','rejected'),('state','active')]:
        assert not should_replan(dict(r,**{k:v}),5,0)
if __name__=='__main__':test()
