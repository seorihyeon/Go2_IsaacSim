"""Causal conditional velocities from the original finite-history IMM, integrated separately."""
import numpy as np
import imm

def branches(hist,cmd,pose,m):
    n=len(cmd);h=np.broadcast_to(hist,(n,6,9)).copy()
    p=np.broadcast_to(pose,(n,3)).copy()
    state=imm.init(h,m);vel=[];prob=[]
    for u in cmd.transpose(1,0,2):
        state=imm.step(state,m,u)
        prob.append(state[0]);vel.append(state[1])
    v=np.stack(vel,1)
    prob=np.stack(prob,1)
    yaw=p[:,None,None,2]+.1*np.cumsum(v[:,:,:,2],axis=1)
    c=np.cos(yaw);s=np.sin(yaw)
    dxy=np.stack([c*v[:,:,:,0]-s*v[:,:,:,1],s*v[:,:,:,0]+c*v[:,:,:,1]],axis=-1)
    xy=p[:,None,None,:2]+.1*np.cumsum(dxy,axis=1)
    q=np.concatenate([v,xy,yaw[...,None]],axis=-1)
    return q,prob

def expected(a):
    w=[];costs=[]
    for i in range(3):
        tag='mode'+str(i)+'_'
        wt=a[tag+'weight'].ravel().astype(float)
        z=a[tag+'cost'].ravel().astype(float)
        parts=[a[tag+'critic_'+k+'Critic'].ravel().astype(float) for k in ('Constraint','Cost','Goal','PathAlign','PathFollow')]
        np.testing.assert_allclose(sum(parts),z,rtol=2e-5,atol=5e-4)
        w.append(wt);costs.append(z)
    w=np.array(w);c=np.array(costs)
    np.testing.assert_allclose(w.sum(0),1,atol=2e-7)
    assert np.all(w>=0) and np.all(np.isfinite(c))
    return (w*c).sum(0)

def audit(a,idx,h,cmd,pose,m):
    q,p=branches(h,cmd,pose,m)
    for i in range(3):
        prefix='mode'+str(i)+'_'
        np.testing.assert_allclose(q[:,:,i],a[prefix+'sample'].reshape(103,30,6),atol=5e-5)
        np.testing.assert_allclose(q[:,-1,i,3:],a[prefix+'endpoint'][idx],atol=5e-5)
        np.testing.assert_allclose(p[:,:,i].mean(1),a[prefix+'weight'].ravel()[idx],atol=1e-5)


        # Goal weight 5 and all three local targets inside the fixed 1.4 m critic radius.
        goal=a['metadata'].ravel()[3:5]
        cost=5*np.linalg.norm(q[:,:,i,3:5]-goal,axis=-1).mean(1)
        np.testing.assert_allclose(cost,a[prefix+'critic_GoalCritic'].ravel()[idx],atol=7e-5)
