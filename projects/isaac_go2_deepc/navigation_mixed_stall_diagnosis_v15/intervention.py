from study import *
from paths import pairs
def swap_training():
    orig,tags,_=data('extra');patched=[v.copy() for v in orig];old_active,old_st,_=masks(orig)
    alt=json.loads((R/'balanced/data_protocol.json').read_text())['episodes']
    swaps=[]
    for e in alt:
        d=windows(e,1)
        for k in range(58,88):
            i=tags.index((e['source'],k));j=list(d[-1]).index(k+33)
            for component,a in zip(patched,d[:4]):component[i]=a[j]
            swaps.append(i)
    act,st,mv=masks(patched)
    assert np.array_equal(orig[0][:,:,6:],patched[0][:,:,6:]) and np.array_equal(orig[1],patched[1])
    assert len(set(swaps))==240
    save('swap_check.json',dict(replacements=len(swaps),identical_u36=True,old_stall=int(sum(old_st[swaps])),new_stall=int(sum(st[swaps])),new_moving=int(sum(mv[swaps])),new_data_hash=[sha(e['path']) for e in alt]))
    return [np.concatenate([z,w]) for z,w in zip(data('train')[0],patched)]
def solve(name,d):
    cfg=json.loads((A/'coefficients.json').read_text())[name];m=model(name)
    h,u,y,p=d
    x=features(h,u[:,0],m,m['poly'])
    r=region(u[:,0],m['gate']) if name=='piece' else np.zeros(len(y),int)
    weights=np.where(stationary(y,p),5.,1.)
    for i in range(len(m['coef'])):
        mask=r==i
        z=x[mask];left=z.T*weights[mask]
        pen=np.eye(z.shape[1])*cfg['lam'];pen[-1,-1]=0.
        m['coef'][i]=np.linalg.solve(left@z+pen,left@y[mask,0])
    return m
def evaluate():
    swap=swap_training();pair_d,pr=pairs()
    rows=[];allcases=[];history=[];matching=[]
    for stage in ['base','plus','swap']:
        if stage=='swap':
            bank={n:solve(n,swap) for n in models[:3]}
            for key,seed in [('mlp',4471),('mlp2',4472)]:
                f=out/f'swap_{seed}.json'
                if f.exists():bank[key]={k:np.asarray(v,float) for k,v in json.loads(f.read_text()).items()}
        else:bank=loadmodels(stage=='plus')
        if '--partial' not in sys.argv:assert len(bank)==5
        for name,m in bank.items():
            if 'coef' in m:np.save(R/'evidence'/f'{stage}_{name}_coef.npy',m['coef'])
            for r in detail(m,name):history.append(dict(stage=stage,**r))
            for group in ['near','far','pairs','fresh']+([] if '--partial' in sys.argv else ['test']):
                if group=='pairs':d=pair_d;tag=[(str(z['seed'])+'_'+z['approach'],139) for z in pr];bands=np.array([z['approach'] for z in pr])
                else:d,tag,bands=data(group)
                h,u,y,p=d;act,st,mv=masks(d)
                for method in ('recursive','measured'):
                    path,s=rollout(h,u,p[:,0],2,m) if method=='recursive' else teach(d,m)
                    guess=stationary(s,np.concatenate([p[:,:1],path],1))
                    err=np.linalg.norm(path[:,-1,:2]-p[:,-1,:2],axis=1)
                    est=np.linalg.norm(path[:,-1,:2]-p[:,0,:2],axis=1)
                    if method=='recursive':
                        for i,(n,k) in enumerate(tag):
                            allcases.append(dict(stage=stage,model=name,group=group,episode=n,k=k,active=act[i],stalled=st[i],estimate_stall=guess[i],actual_m=np.linalg.norm(p[i,-1,:2]-p[i,0,:2]),predicted_m=est[i],error_m=err[i]))
                    for band in ['all']+(sorted(set(bands)) if group in ('pairs','test') else []):
                        sel=(bands==band) if band!='all' else np.ones(len(h),bool)
                        row=dict(stage=stage,model=name,group=group,band=band,method=method,**agg(d,path,s,sel))
                        rows.append(row)
                        if group in ('near','pairs','test') and band=='all' and method=='recursive':
                            print(stage,name,group,row['tp'],row['fp'],round(row['xy3']*100,2),round((row['stall_xy3'] or 0)*100,2))
    write('forecast.csv',rows);write('history_reset.csv',history);write('windows.csv',allcases)
if __name__=='__main__':evaluate()
