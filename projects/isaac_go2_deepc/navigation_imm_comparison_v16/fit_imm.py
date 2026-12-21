import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from models import R,V,windows,sha,np,json
from imm import gate_inputs,simulate
specs=json.loads((V/'data_protocol.json').read_text())['episodes']
digest=json.loads((V/'model_validation.json').read_text())['data']
assert all(sha(e['path'])==h['sha256'] for e,h in zip(specs,digest))
def getdata(split):
    return [np.concatenate(z) for z in zip(*[windows(e,1)[:4] for e in specs if e['split']==split])]
h,u,y,p=getdata('train');u=u[:,0];prev=h[:,-1,6:];v=h[:,-1,:3];target=y[:,0,:3]
val=[x[::3] for x in getdata('validation')]
assert len(v)==13220 and len(val[0])==1130
X=gate_inputs(u,prev)
def tree(before,after,depth,minsize):
    nodes=[]
    def build(idx,d):
        loc=len(nodes);counts=np.bincount(after[idx],minlength=3);col=(counts+.05)/(len(idx)+.15)
        nodes.append([0,0.,loc,loc,*col])
        if d==depth or len(idx)<2*minsize or counts.max()==len(idx):return loc
        F=X[idx];labels=np.eye(3)[after[idx]];best=(.15,None)
        for j in range(F.shape[1]):
            # Command bin boundaries lie between common control setpoints.
            t=F[:,j];width=.01 if j%3==2 else .005
            z=np.floor(t/width+.5).astype(int)
            bins=np.arange(z.min(),z.max())
            if not len(bins):continue
            c=np.array([np.bincount(z-z.min(),weights=l,minlength=len(bins)+1) for l in labels.T]).T.cumsum(0)[:-1]
            k=c.sum(1);ok=(k>=minsize)&(len(idx)-k>=minsize)
            if not ok.any():continue
            split=((c[ok]**2).sum(1)/k[ok]+((counts-c[ok])**2).sum(1)/(len(idx)-k[ok])-(counts**2).sum()/len(idx))
            j0=np.argmax(split)
            if split[j0]>best[0]:best=(split[j0],(j,(bins[ok][j0]+.5)*width-1e-8))
        if best[1] is not None:
            j,t=best[1];mask=F[:,j]<=t
            children=[build(idx[a],d+1) for a in (mask,~mask)]
            nodes[loc][:4]=[j,t,*children]
        return loc
    root=[build(np.flatnonzero(before==k),0) for k in range(3)]
    return np.array(nodes),np.array(root)
def fit(depth,size,lo,hi):
    label=lambda a:np.digitize(np.linalg.norm(a[:,:2],axis=1),[lo,hi])
    before=label(v);after=label(target);nodes,root=tree(before,after,depth,size)
    coeff=[];Q=[]
    for k in range(3):
        mask=after==k;weights=[];vari=[]
        for j in range(3):
            Z=np.column_stack([v[:,j],u,prev,np.ones(len(u))])[mask];z=target[mask,j]
            W=np.linalg.solve(Z.T@Z+np.diag([.025]*7+[0]),Z.T@z)
            assert abs(W[0])<1
            weights.append(W);vari.append(max(np.mean((z-Z@W)**2),[.002,.002,.015][j]**2))
        coeff.append(weights);Q.append(vari)
    return dict(nodes=nodes,root=root,coef=np.array(coeff),Q=np.array(Q),R=np.square([.004,.004,.02]),depth=np.array(depth),prior=np.bincount(before)/len(before))
records=[];best=1.e10
def stationary(q,s):
    return (np.linalg.norm(s[:,:,:2],axis=2).mean(1)<.01)&(np.linalg.norm(q,axis=2).max(1)<.02)
for lo,hi in [(.012,.055),(.018,.07)]:
    for depth,size in [(4,45),(6,24),(8,12)]:
        m=fit(depth,size,lo,hi);a,b,c,d=val
        path,s=simulate(a,b,d[:,0],m)
        tr=stationary(d[:,1:,:2]-d[:,:1,:2],c)
        err=np.linalg.norm(path[:,-1,:2]-d[:,-1,:2],axis=1)
        score=float(np.average(err**2,weights=1+4*tr))
        row=dict(lo=lo,hi=hi,depth=depth,minsize=size,nodes=len(m['nodes']),score=score,med=float(np.median(err)),p90=float(np.quantile(err,.9)))
        print(row);records.append(row)
        if score<best:best=score;choice=m;selected=row
(R/'evidence/fit_imm.json').write_text(json.dumps(dict(grid=records,selected=selected,training=13220,validation=1130,episodes=digest),indent=1))
(R/'imm.json').write_text(json.dumps({k:v.tolist() for k,v in choice.items()}))
def array(k,v):
    return 'inline constexpr double '+k+'[]={'+','.join(str(float(z)) for z in np.array(v).ravel())+'};\n'
(R/'instrumented/imm_weights.hpp').write_text('#pragma once\nnamespace imm16 {\n'+''.join(array(k,v) for k,v in choice.items())+'}\n')
print('SELECT',selected,choice['coef'][:,:,0])
