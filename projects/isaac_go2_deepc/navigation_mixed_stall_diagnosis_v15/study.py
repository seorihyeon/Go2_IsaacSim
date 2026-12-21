import os,sys,csv,json,math,hashlib
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1'
R=Path(__file__).resolve().parent
A=R.parent/'navigation_arx_comparison_v14';V=R.parent/'navigation_mixed_response_v13'
sys.path.insert(0,str(A))
from response_numpy import np, model, features, region, rollout, infer
from models import windows,stationary,sha
from analyze import read_rows
from predict_eval import classify
from functools import lru_cache
models=['arx','poly','piece','mlp']
old=json.loads((V/'data_protocol.json').read_text())['episodes']
new=json.loads((R/'data_protocol.json').read_text())['episodes']
fresh=json.loads((A/'data_protocol.json').read_text())['episodes']
out=R/'results'
def write(name,rows):
    with (out/name).open('w',encoding='utf-8-sig',newline='') as f:
        c=csv.DictWriter(f,fieldnames=list(rows[0]));c.writeheader();c.writerows(rows)
def save(name,rows):
    (out/name).write_text(json.dumps(rows,indent=1,allow_nan=False,default=lambda x:x.item()))
def nav(mission):
    folder=A/'results'/f'test9142_arx_structured_{mission}_baseline'
    rows=read_rows(folder/'trace.csv')
    def fields(keys):return np.array([[r[k] for k in keys.split()] for r in rows],float)
    return dict(states=fields('vx vy wz roll pitch height'),poses=fields('x y yaw'),commands=fields('applied_vx applied_vy applied_wz'),links=np.load(folder/'link_transforms.npz')['transforms'][19:20*len(rows):20],rows=rows)
@lru_cache(None)
def data(group):
    specs={'train':[e for e in old if e['split']=='train'],'val':[e for e in old if e['split']=='validation'],'fresh':fresh,'extra':[e for e in new if e['split']=='train'],'test':[e for e in new if e['split']=='test'],'near':[dict(name='reverse_near')],'far':[dict(name='reverse_goal')]}[group]
    items=[];labels=[];bands=[]
    for e in specs:
        if group in ['near','far']:
            d=nav(e['name']);s,u,p=[d[k] for k in ['states','commands','poses']]
            k=np.array([i for i in range(29,len(s)-30) if d['rows'][i]['sync_kind']=='fresh' and d['rows'][i]['sync_status']==0])
            j=k[:,None]+np.arange(1,31)
            h=np.column_stack((s,u))[k[:,None]+np.arange(-5,1)]
            part=[h,u[j],s[j],p[k[:,None]+np.arange(31)]]
        else:
            h,u,y,p,k=windows(e,5 if group in ('fresh','test') else 1);part=[h,u,y,p]
        items.append(part)
        labels.extend([(e['name'],int(i)) for i in k])
        bands.extend([next((z['band'] for z in e.get('stages',[]) if i>=z['first']+5 and i+30<=z['last']),'transition') for i in k])
    return [np.concatenate(b) for b in zip(*items)],labels,np.array(bands)
def masks(d):
    h,u,y,p=d
    active=(np.linalg.norm(u[:,:,:2],axis=2)>=.03).mean(1)>=.8
    stalled=stationary(y,p)&active
    moving=(np.linalg.norm(y[:,:,:2],axis=2).mean(1)>.03)&(np.linalg.norm(p[:,-1,:2]-p[:,0,:2],axis=1)>=.06)
    return active,stalled,moving
def coverage(group):
    d,tags,bands=data(group)
    h,u,y,p=d
    active,stalled,moving=masks(d)
    ret=[]
    for band,ctr,tol in [('near',[-.1374,-.0828,-.0673],[.01,.025,.06]),('far',[-.146,-.112,-.655],[.01,.035,.06])]:
        r=np.max(abs(u-ctr)/tol,axis=2)
        for ratio in [1.,2.]:
            for label,m in [('first',r[:,0]<=ratio),('full',r.max(1)<=ratio)]:
                ret.append(dict(group=group,band=band,tolerance=ratio,when=label,count=int(m.sum()),episodes=len({tags[i][0] for i in np.flatnonzero(m)}),stall=int(sum(m&stalled)),moving=int(sum(m&moving)),closest=float((r[:,0] if label=='first' else r.max(1)).min())))
    return ret
def fit(which,aug):
    raw=model(which)
    d=data('train')[0]
    if aug:d=[np.concatenate([v,w]) for v,w in zip(d,data('extra')[0])]
    h,u,y,p=d
    config=json.loads((A/'coefficients.json').read_text())[which]
    feat=features(h,u[:,0],raw,raw['poly'])
    r=region(u[:,0],raw['gate']) if raw['gate'] else np.zeros(len(u),int)
    wt=1+4.*stationary(y,p);co=[]
    for i in range(len(raw['coef'])):
        idx=r==i;f=feat[idx];left=f.T*wt[idx]
        pen=config['lam']*np.eye(f.shape[1]);pen[-1,-1]=0
        co.append(np.linalg.solve(left@f+pen,left@y[idx,0]))
    if not aug:np.testing.assert_allclose(raw['coef'],co,atol=1e-10)
    return dict(raw,coef=np.asarray(co))
def loadmodels(aug=False):
    bank={name:fit(name,aug) for name in models[:3]}
    for seed in [4471,4472]:
        key='mlp' if seed==4471 else 'mlp2'
        if not aug and seed==4471:bank[key]=model('mlp');continue
        file=out/(('plus' if aug else 'base')+f'_{seed}.json')
        if file.exists():bank[key]={k:np.asarray(v,float) for k,v in json.loads(file.read_text()).items()}
    return bank
def teach(d,m):
    h,u,y,p=d
    seq=np.concatenate([h,np.concatenate([y,u],axis=2)],axis=1)
    s=np.stack([infer(seq[:,i:i+6],u[:,i],m) for i in range(30)],1)
    return integrate(s,p)
def integrate(s,p):
    yaw=p[:,:1,2]+np.cumsum(.1*s[:,:,2],axis=1)
    x=np.cos(yaw)*s[:,:,0]-np.sin(yaw)*s[:,:,1];y=np.sin(yaw)*s[:,:,0]+np.cos(yaw)*s[:,:,1]
    q=p[:,:1,:2]+.1*np.cumsum(np.stack([x,y],2),axis=1)
    return np.concatenate([q,yaw[:,:,None]],axis=2),s
def med(v):return float(np.median(v)) if len(v) else None
def agg(d,path,s,sel):
    h,u,y,p=d
    err=np.linalg.norm(path[:,:,:2]-p[:,1:,:2],axis=2)
    a,st,mv=masks(d);m=a&sel
    guess=stationary(s,np.concatenate([p[:,:1],path],axis=1))
    c=classify(st[m],guess[m])
    return dict(n=int(sel.sum()),active=int(m.sum()),stall=int(sum(st&m)),xy3=med(err[sel,29]),p90=float(np.quantile(err[sel,29],.9)) if sel.any() else None,
       moving_xy3=med(err[sel&mv,29]),stall_xy3=med(err[sel&st,29]),**c)
def detail(m,n):
    d,tags,_=data('near');i=tags.index(('reverse_near',109));h,u,y,p=[z[i:i+1] for z in d];records=[]
    for reset in [1,2,5,10,30]:
        hist=h.copy();states=[]
        for k in range(30):
            if k%reset==0:hist=np.concatenate([h,np.concatenate([y[:,:k],u[:,:k]],2)],1)[:,-6:].copy()
            z=infer(hist,u[:,k],m);states.append(z)
            hist=np.concatenate([hist[:,1:],np.concatenate([z,u[:,k]],1)[:,None]],1)
        path,s=integrate(np.stack(states,1),p)
        e=np.linalg.norm(path[0,:,:2]-p[0,1:,:2],axis=1)
        records.append(dict(model=n,reset=reset,v0=float(np.linalg.norm(s[0,0,:2])),mean_speed=float(np.linalg.norm(s[0,:,:2],axis=1).mean()),error01=e[0],error1=e[9],error3=e[-1],excursion=float(np.linalg.norm(path[0,:,:2]-p[0,0,:2],axis=1).max())))
    return records
def compare(aug):
    bank=loadmodels(aug);rows=[];recs=[]
    for n,m in bank.items():
        recs.extend(detail(m,n))
        for g in ['near','far','fresh']+(['test'] if aug or (R/'data/test_36106_1/result.json').is_file() else []):
            d,tags,b=data(g);h,u,y,p=d
            for mode in ['recursive','measured']:
                path,s=rollout(h,u,p[:,0],2,m) if mode=='recursive' else teach(d,m)
                for band in ['all']+(sorted(set(b)) if g=='test' else []):
                    sel=(b==band) if band!='all' else np.ones(len(h),bool)
                    rows.append(dict(aug=aug,model=n,group=g,band=band,method=mode,**agg(d,path,s,sel)))
    return rows,recs
if __name__=='__main__':
    complete='--full' in sys.argv
    groups=['train','near','far']+(['extra','test'] if complete else [])
    cv=sum((coverage(g) for g in groups),[]);write('coverage.csv',cv)
    for r in cv:
        if r['tolerance']==1:print(*r.values())
    rows=[];recs=[]
    for aug in ([False,True] if complete else [False]):
        a,b=compare(aug);rows+=a;recs+=b
    for r in recs:
        if r['reset'] in [1,30]:print(r['model'],r['reset'],round(r['v0'],4),round(r['error3']*100,3))
    write('forecast.csv',rows);write('history_reset.csv',recs)
    if complete:assert len(recs)==50
