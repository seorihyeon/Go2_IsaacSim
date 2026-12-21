"""Audit the deployed sampler with float32 ROS limit products and float32 sample subtraction.
All physical constraints, original verifier tolerances and outcome definitions remain unchanged.
"""
import verify_v18 as v
from verify_v18 import R,seq,candidates,np,math,json,META
from audit_common import DELTA,LOW,HIGH,NORM
import sys
base=v.proposed_subset
def reconstruct(a,previous,indices,sampler_policy=0,lowprec=True,limits=True):
    assert sampler_policy==0
    m=dict(zip(META,a['metadata'].ravel()))
    hi=np.array([m['vx_max'],m['vy_max'],m['wz_max']],float) if limits else HIGH
    lo=np.array([m['vx_min'],-m['vy_max'],-m['wz_max']],float) if limits else LOW
    delta=np.array([m['dt']*m[k] for k in ('ax_max','ay_max','az_max')],float) if limits else DELTA
    assert np.max(abs(delta-DELTA))<2e-8 and np.max(abs(hi-HIGH))<2e-8 and np.max(abs(lo-LOW))<2e-8
    nominal=seq(a,'nominal');raw=candidates(a,'sampled')[indices]
    diff=raw-nominal
    if lowprec:diff=diff.astype(np.float32).astype(float)
    x=np.zeros_like(raw);x[:,0]=previous
    for j in range(1,30):x[:,j]=.9*x[:,j-1]+math.sqrt(.19)*diff[:,j] if j>1 else math.sqrt(.19)*diff[:,j]
    x[:,1:]+=nominal[1:]
    grid=[[x,y,w] for w in (-.7,0,.7) for y in (-.2,0,.2) for x in (-.15,-.075,0,.15,.30)]
    for i,k in enumerate(indices):
        if k<450:x[i,1:]=grid[k%45]
    x=np.clip(x,lo,hi)
    x[:,:,:2]*=np.minimum(1.,NORM/np.maximum(np.hypot(x[:,:,0],x[:,:,1]),1e-40))[:,:,None]
    for j in range(1,30):
        prev=x[:,j-1];x[:,j]=np.clip(x[:,j],prev-delta,prev+delta)
        for k in np.flatnonzero(np.hypot(x[:,j,0],x[:,j,1])>NORM):
            b,c=prev[k,:2];u,w=x[k,j,:2]-prev[k,:2];l,h=0.,1.
            for _ in range(54):
                t=(h+l)/2
                if math.hypot(b+t*u,c+t*w)<=.30:l=t
                else:h=t
            x[k,j,:2]=[b+l*u,c+l*w]
    return x
def audit(n):
    differences=[];maximum=[]
    def compare(a,previous,indices,sampler_policy):
        y=candidates(a)[indices];z=reconstruct(a,previous,indices,sampler_policy)
        maximum.append(float(np.abs(z-y).max()))
        old=base(a,previous,indices,sampler_policy)
        if not np.allclose(y,old,atol=5.e-6,rtol=2.e-5):
            q=dict(observation=int(a['sync'].ravel()[0]),original_max=float(abs(y-old).max()),deployed_max=maximum[-1])
            for name,lp,lim in [('subtraction_only',True,False),('limits_only',False,True)]:
                q[name]=float(abs(y-reconstruct(a,previous,indices,sampler_policy,lp,lim)).max())
            differences.append(q);print(q,flush=True)
        return z
    v.proposed_subset=compare
    try:s=v.verify_trial(R/'results'/n)
    finally:v.proposed_subset=base
    a=dict(trial=n,discrepancies=differences,count=len(maximum),largest_deployed_error=max(maximum))
    print(a,flush=True)
    (R/'results'/(n+'_precision.json')).write_text(json.dumps(a,indent=2))
if __name__=='__main__':
    names=sys.argv[1:]
    if names==['--all']:names=[t['name'] for t in json.loads((R/'protocol.json').read_text())['trials']]
    assert names
    for n in names:audit(n)
