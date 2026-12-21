import os,json,hashlib
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
from response_numpy import np,rollout,load
R=Path(__file__).resolve().parent
V=R.parent/'navigation_mixed_response_v13'
names=['arx','poly','piece','mlp']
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
def fit():
    specs=json.loads((V/'data_protocol.json').read_text())['episodes']
    hashes={x['name']:x['sha256'] for x in json.loads((V/'model_validation.json').read_text())['data']}
    assert sha(R/'response_model.json')==json.loads((V/'protocol.json').read_text())['model_sha256']['refit']
    assert all(sha(e['path'])==hashes[e['name']] for e in specs)
    def split(which,stride):
        batch=[windows(e,1)[:4] for e in specs if e['split']==which]
        return [np.concatenate(z)[::stride] for z in zip(*batch)]
    h,u,y,p=split('train',1);val=split('validation',3)
    base=load(1);x=features(h,u[:,0],base,False);reg={}
    logs=dict(train=len(h),validation=len(val[0]),mlp=score(base,val),sha256=hashes)
    wt=1.+4.*stationary(y,p)
    for name in names[:3]:
        a=features(h,u[:,0],base,name=='poly')
        best=None;records=[]
        for gate in ([[-.14,.10,.30],[-.135,.08,.40],[-.115,.12,.25],[-.14,.05,.45]] if name=='piece' else [None]):
            g=region(u[:,0],gate) if gate else np.zeros(len(a),int)
            assert g.min()==0 and g.max()==(4 if gate else 0)
            grams=[]
            for i in range(g.max()+1):
                keep=g==i;z=a[keep];wz=z.T*wt[keep]
                grams.append((wz@z,wz@y[keep,0]))
            for lam in [.1,1.,10.,100.,1000.]:
                penalty=lam*np.eye(a.shape[1]);penalty[-1,-1]=0
                coef=np.array([np.linalg.solve(xx+penalty,xy) for xx,xy in grams])
                m=dict(base,coef=coef,gate=gate,poly=name=='poly')
                loss=score(m,val)
                record=dict(lam=lam,gate=gate,validation_loss=loss,rows=np.bincount(g).tolist())
                records.append(record)
                if best is None or loss<best['validation_loss']:best=dict(record,coef=coef.tolist(),poly=m['poly'])
        reg[name]=best;logs[name]=records
        print(name,{k:v for k,v in best.items() if k!='coef'},flush=True)
    (R/'coefficients.json').write_text(json.dumps(reg))
    (R/'evidence/fit.json').write_text(json.dumps(logs,indent=2))
    print('MLP',logs['mlp'],'windows',len(h),len(val[0]))
    def arr(k,v):return 'inline constexpr double '+k+'[]={'+','.join(map(str,np.array(v,dtype=float).ravel()))+'};\n'
    text='#pragma once\nnamespace arx14 {\n'+arr('gate',reg['piece']['gate'])
    for name in reg:text+=arr(name,np.asarray(reg[name]['coef']).transpose(0,2,1))
    (R/'instrumented/arx_weights.hpp').write_text(text+'}\n')
if __name__=='__main__':
    from response_numpy import features,region
    fit()
