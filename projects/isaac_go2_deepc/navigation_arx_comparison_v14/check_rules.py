"""Small hand-derived boundaries, paired noise and negative controls for reported metrics."""
from models import *
from response_numpy import region,model,infer
from predict_eval import classify
from report_outcomes import outcome_flags
from stall_metrics import blocks
import copy
def check():
    g=model('piece')['gate']
    u=np.array([[-.14,0,0],[-.13999,0,0],[-.15,-.05,0],[-.15,-.05,.45],[-.01,0,.5],[-.15,.0499,-.4499]])
    assert region(u,g).tolist()==[1,0,2,3,4,1]
    h=np.zeros((len(u),6,9));test=model('piece')
    test['coef'][:]=0
    for i in range(5):test['coef'][i,-1,:]=i
    assert infer(h,u,test)[:,0].tolist()==[1.,0.,2.,3.,4.,1.]
    test['gate']=[-.14,.07,.45]
    assert infer(h,u,test)[2,0]!=2.
    test=model('poly');test['coef'][:]=0;test['coef'][0,57+36+1,0]=1.
    # Normalized vx * vy = (-.15/.30)*(.1/.2) = -.25. Both scales are float32.
    val=infer(h[:1],np.array([[-.15,.1,0]]),test)[0,0]
    assert abs(val+.25)<1e-7
    assert outcome_flags(True,True,.25)['strict25']
    assert not outcome_flags(True,True,.25001)['strict25']
    assert not outcome_flags(True,None,.23)['operational_success']
    d=classify(np.array([1,1,0,0,0],bool),np.array([1,0,0,1,0],bool))
    assert (d['tp'],d['fp'],d['tn'],d['fn'],d['accuracy'],d['sensitivity'])==(1,1,2,1,.6,.5)
    y=np.zeros((3,30,6));p=np.zeros((3,31,3));p[1,-1,0]=.02;y[2,:,0]=.010001
    assert stationary(y,p).tolist()==[True,False,False]
    rows=[dict(t=i*.1,sync_kind='fresh',sync_status=0,goal_distance=.30,applied_vx=-.03 if 1<=i<=8 else 0.,applied_vy=0.,vx=0.,vy=0.) for i in range(11)]
    assert blocks(rows,0)[1]==1
    rows[1]['applied_vx']=0.;assert blocks(rows,0)[1]==0
    rows[1]['applied_vx']=-.03;rows[0]['sync_status']=1;assert blocks(rows,0)[1]==0
    print("PASS: region thresholds, polynomial terms, wrong branch, strict25, confusion, stall geometry, 80% activation and ACK alignment")
if __name__=='__main__':check()
