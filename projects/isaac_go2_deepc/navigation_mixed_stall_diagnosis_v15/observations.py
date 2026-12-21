"""Matched body/feet histories. Use complete episodes and do not expose future state."""
from study import *
def history(group):
    specs={'train':[e for e in old if e['split']=='train'],'val':[e for e in old if e['split']=='validation'],'fresh':fresh,'extra':[e for e in new if e['split']=='train'],'test':[e for e in new if e['split']=='test'],'near':[dict(name='reverse_near')],'far':[dict(name='reverse_goal')]}[group]
    d,tags,bands=data(group)
    index=np.array([i for i,(_,k) in enumerate(tags) if k>=36])
    h,u,y,p=[v[index] for v in d]
    all_h=[];all_f=[]
    for e in specs:
        a=nav(e['name']) if group in ('near','far') else np.load(e['path'])
        s,c=a['states'].astype(float),a['commands'].astype(float)
        if 'links' in a:l=a['links'].astype(float)
        else:l=np.load(Path(e['source']).with_name('physics.npz'))['links'][19::20].astype(float)
        pos=a['poses']
        assert l.shape==(len(pos),19,7) and abs(l[:,0,:2]-pos[:,:2]).max()<1e-5
        rel=l[:,15:19,:3]-l[:,:1,:3]
        cs=np.cos(pos[:,2:3]);sn=np.sin(pos[:,2:3])
        feet=np.stack([rel[:,:,0]*cs+rel[:,:,1]*sn,-rel[:,:,0]*sn+rel[:,:,1]*cs,rel[:,:,2]],2).reshape(len(s),12)
        k=np.array([j for n,j in tags if n==e['name'] and j>=36],int)
        all_h.append(np.column_stack((s,c))[k[:,None]+np.arange(-17,1)])
        all_f.append(feet[k[:,None]+np.arange(-5,1)])
    hx=np.concatenate(all_h);f=np.concatenate(all_f)
    np.testing.assert_allclose(hx[:,-6:],h,atol=1e-8)
    act,st,mv=masks([h,u,y,p])
    assert np.isfinite(f).all()
    return dict(h=hx.astype('f'),feet=f.astype('f'),u=u.astype('f'),active=act,stalled=st,moving=mv,index=index)
def export(group):
    h=history(group)
    np.savez(R/'work'/(group+'.npz'),**h)
    print(group,len(h['index']),sum(h['active']),sum(h['stalled']),flush=True)
if __name__=='__main__':
    for g in sys.argv[1:]:export(g)
