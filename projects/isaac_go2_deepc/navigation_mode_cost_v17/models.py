import os,json,hashlib
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
from response_numpy import np,rollout,load
R=Path(__file__).resolve().parent
V=R.parent/'navigation_mixed_response_v13'
names=['piece','mlp','imm','branch']
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
def windows(spec,stride):
    a=np.load(spec['path']);s,u,p=a['states'],a['commands'],a['poses']
    assert np.isfinite(s).all() and np.isfinite(p).all() and np.allclose(u,spec['commands'],atol=1.e-6)
    k=np.array([i for i in range(24,len(s)-30,stride) if np.all(abs(s[i-5:i+31,3:5])<=.8) and s[i-5:i+31,5].min()>=.1],int)
    h=np.column_stack([s,u])[k[:,None]+np.arange(-5,1)]
    j=k[:,None]+np.arange(1,31)
    return h.astype(float),u[j].astype(float),s[j].astype(float),p[k[:,None]+np.arange(31)],k
def stationary(y,p):
    return (np.linalg.norm(y[:,:,:2],axis=2).mean(1)<.01)&(np.linalg.norm(p[:,1:,:2]-p[:,:1,:2],axis=2).max(1)<.02)
def score(m,d):
    h,u,y,p=d
    path,s=rollout(h,u,p[:,0],2,m)
    a=np.mean(((s-y)/m['scale'])**2,axis=(1,2))
    b=2*np.mean(((path[:,:,:2]-p[:,1:,:2])/.15)**2,axis=(1,2))
    c=.2*np.mean(((path[:,:,2]-np.unwrap(p[:,:,2],axis=1)[:,1:])/.2)**2,axis=1)
    return float(np.mean((a+b+c)*(1+4*stationary(y,p))))
