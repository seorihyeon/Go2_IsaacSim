from study import *
from observations import history
def probe(q,kind,aug,seed):
    flat=lambda x:x.reshape(len(x),-1)
    u=q['u'][:,:1] if kind=='57' else q['u']
    xs=[flat(u)]
    if kind!='commands':xs.append(flat(q['h'][:,-(18 if kind=='long' else 6):]))
    if kind=='feet':xs.append(flat(q['feet']))
    x=np.column_stack(xs).astype(float)
    with np.load(R/'evidence'/f'probe_{aug}_{kind}_{seed}.npz') as w:
        x=(x-w['mean'])/w['scale']
        for j in [0,2,4]:
            x=x@w[f'{j}.weight'].T+w[f'{j}.bias']
            if j!=4:x=np.tanh(x)
    return 1./(1.+np.exp(-x[:,0]))
def score(q,probs):
    ix=q['active'];truth=q['stalled'][ix]
    return dict(**classify(truth,probs[ix]>=.5),brier=np.mean((truth-probs[ix])**2))
def process(groups,levels):
    rows=[];byseed=[]
    for g in groups:
        if g=='pairs':q=dict(np.load(R/'work/pairs.npz'))
        else:q=dict(np.load(R/'work'/(g+'.npz')))
        v=q['h'][:,-6:,:2]
        # A persistence control based only on past body speed. No measured future is used.
        persistent=(np.linalg.norm(v,axis=2).mean(1)<.01).astype(float)
        rows.append(dict(group=g,training='none',input='persistence',**score(q,persistent)))
        for train in levels:
            for kind in ['commands','57','body','long','feet']:
                pp=[]
                for seed in [503,504,505]:
                    prob=probe(q,kind,train,seed)
                    pp.append(prob)
                    byseed.append(dict(group=g,training=train,input=kind,seed=seed,**score(q,prob)))
                row=dict(group=g,training=train,input=kind,**score(q,np.mean(pp,0)))
                rows.append(row)
        if g=='near' or g=='test':
            for r in rows:
                if r['group']==g:print(g,r['training'],r['input'],r['tp'],r['fp'],round(r['balanced'] or 0,3))
    write('probes.csv',rows);write('probe_seeds.csv',byseed)
if __name__=='__main__':
    if '--full' in sys.argv:
        from observations import export
        export('test')
        process(['near','far','fresh','test','pairs'],['base','plus'])
    else:process(['near','far','fresh'],['base'])
