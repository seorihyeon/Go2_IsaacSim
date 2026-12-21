"""Read observation-only optimizer arrays; independently reconstruct every stage."""
import gzip,struct,sys
from pathlib import Path
sys.path.insert(0,r'D:\IsaacSim\dependencies\analysis_v7')
import numpy as np

AXES=['vx','vy','wz']
META=['x','y','yaw','goal_x','goal_y','speed_vx','speed_vy','speed_wz','temperature','gamma','shift','dt',
      'ax_max','ax_min','ay_max','ay_min','az_max','vx_min','vx_max','vy_max','wz_max','std_vx','std_vy','std_wz']
def read(path):
    with gzip.open(path,'rb') as f:
        assert f.read(8)==b'GO2MPPI1'
        cycle,start,end,stamp=struct.unpack('<4Q',f.read(32));n,failed=struct.unpack('<2I',f.read(8));a={}
        for _ in range(n):
            size=struct.unpack('<I',f.read(4))[0];name=f.read(size).decode();r,c=struct.unpack('<2I',f.read(8))
            a[name]=np.frombuffer(f.read(4*r*c),dtype='<f4').reshape(r,c).copy()
        assert not f.read(1)
    return dict(cycle_id=cycle,start_ns=start,end_ns=end,stamp_ns=stamp,failed=bool(failed),arrays=a)
def seq(a,prefix):return np.stack([a[prefix+'_'+axis].ravel() for axis in AXES],axis=-1).astype(float)
def candidates(a,prefix='candidate'):return np.stack([a[prefix+'_'+axis] for axis in AXES],axis=-1).astype(float)
def softmax(cost,temperature):
    value=np.exp(-(cost.astype(float)-float(np.min(cost)))/temperature);return value/value.sum()
def constrain(sequence,m):
    v=np.clip(sequence,[m['vx_min'],-m['vy_max'],-m['wz_max']],[m['vx_max'],m['vy_max'],m['wz_max']])
    # Same symmetric physical accelerations are configured for all study arms.
    assert abs(m['ax_max']+m['ax_min'])<1e-6 and abs(m['ay_max']+m['ay_min'])<1e-6
    delta=m['dt']*np.array([m['ax_max'],m['ay_max'],m['az_max']])
    for j in range(1,len(v)):v[j]=np.maximum(v[j-1]-delta,np.minimum(v[j-1]+delta,v[j]))
    return v
def sg(sequence,history):
    if len(sequence)<21:return sequence.copy()
    # Independent convolution over historical input + padded future, preserving
    # the last sample as the actual 1.3.14 implementation does.
    kernel=np.array([-21,14,39,54,59,54,39,14,-21],float)/231
    padded=np.concatenate([history,sequence,np.repeat(sequence[-1:],4,axis=0)])
    out=sequence.copy()
    for j in range(len(sequence)-1):out[j]=kernel@padded[j:j+9]
    return out
def verify(frame):
    assert not frame['failed'];a=frame['arrays'];m=dict(zip(META,a['metadata'].ravel()));offset=int(m['shift'])
    c=candidates(a);nominal=seq(a,'nominal');weights=a['weights'].ravel().astype(float)
    critic_sum=sum(v.ravel().astype(float) for k,v in a.items() if k.startswith('critic_') and k!='critic_total')
    critic=a['critic_total'].ravel().astype(float);total=a['total_cost'].ravel().astype(float)
    gamma=sum(m['gamma']/m['std_'+axis]**2*np.sum(nominal[:,i]*(c[:,:,i]-nominal[:,i]),axis=1) for i,axis in enumerate(AXES))
    np.testing.assert_allclose(critic_sum,critic,atol=3e-4,rtol=2e-5)
    np.testing.assert_allclose(critic+gamma,total,atol=3e-4,rtol=2e-5)
    recomputed_weights=softmax(total,m['temperature']);np.testing.assert_allclose(recomputed_weights,weights,atol=2e-5,rtol=2e-4)
    mean=np.einsum('b,bha->ha',weights,c);weighted=seq(a,'weighted')
    np.testing.assert_allclose(mean,weighted,atol=3e-6,rtol=2e-5)
    limited=constrain(weighted,m);np.testing.assert_allclose(limited,seq(a,'constrained'),atol=3e-6,rtol=2e-5)
    filtered=sg(limited,a['history_before'].astype(float));np.testing.assert_allclose(filtered,seq(a,'filtered'),atol=3e-6,rtol=2e-5)
    np.testing.assert_allclose(filtered[offset],a['returned_command'].ravel(),atol=3e-6,rtol=2e-5)
    np.testing.assert_allclose(a['history_after'][-1],a['returned_command'].ravel(),atol=3e-6,rtol=2e-5)
    next_sequence=np.concatenate([seq(a,'filtered')[1:],seq(a,'filtered')[-1:]]) if offset else seq(a,'filtered')
    np.testing.assert_allclose(next_sequence,seq(a,'next_warmstart'),atol=1e-7,rtol=0)
    return dict(metadata={k:float(v) for k,v in m.items()},offset=offset,weight_sum=float(weights.sum()),
                ess=float(1/np.sum(weights**2)),max_weight=float(weights.max()),
                weight_error=float(np.max(abs(weights-recomputed_weights))),mean_error=float(np.max(abs(mean-weighted))),
                gamma_error=float(np.max(abs(critic+gamma-total))))

def hand_checks():
    # Hand calculation: weights 3/4,1/4 => -.15*3/4+.09*1/4=-.09.
    weights=softmax(np.array([0.,np.log(3.)]),1.)
    assert np.max(abs(weights-[.75,.25]))<1e-14
    controls=np.array([[0.,-.15,-.15],[0.,.09,.09]])
    assert abs((weights@controls)[1]+.09)<1e-14
    assert (weights@controls)[0]==0  # deliberately distinguishes wrong offset.
    sequence=np.full((30,3),-.12);history=np.zeros((4,3));result=sg(sequence,history)
    # Offset1 includes 3 historical zeros and6 nonzero future points.
    expected=-.12*(54+59+54+39+14-21)/231
    assert abs(result[1,0]-expected)<1e-14 and result[-1,0]==-.12
    assert abs(1/np.sum(weights**2)-1.6)<1e-14
    print('HAND_SOFTMAX_OFFSET_SG_CHECKS_PASS')
if __name__=='__main__':hand_checks()
