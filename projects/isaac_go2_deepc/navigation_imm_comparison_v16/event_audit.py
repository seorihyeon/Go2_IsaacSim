"""Independent checks use displacements only. Explain entry failures without re-fitting or changing main scores."""
import math,json,csv
from events import R,dest,write_csv,np,imm
def classify(p,u):
    d=[math.dist(a[:2],b[:2]) for a,b in zip(p,p[1:])]
    if sum(math.hypot(x,y)>=.03 for x,y,w in u)<8:return 'inactive'
    e=max(math.dist(p[0,:2],q[:2]) for q in p)
    if math.fsum(d)<.01 and e<.02:return 'stalled'
    if math.fsum(d)>=.03 and e>=.02:return 'moving'
    return 'uncertain'
def score(p,u,goal):
    kinds=[classify(p[i-10:i+1],u[i-10:i]) for i in range(10,31)]
    return next((j/10 for j,s in enumerate(kinds,10) if s==goal),None),kinds[-1]
def check():
    from events import event,label
    a=np.tile([-.1,0.,0.],(30,1));p=np.zeros((31,3));v=np.zeros((30,3));v[:6,0]=.11;p[1:,0]=np.cumsum(v[:,0])*.1
    assert event(a,v,p,'stalled')==(1.6,'stalled')
    assert event(a,np.zeros_like(v),p*0,'moving')==(None,'stalled')
    a[7:10]=0
    assert label(a[:10],v[:10],p[:11])=='inactive'
    a[7,1]=.03
    assert label(a[:10],v[:10],p[:11])=='moving'
    assert label(a[:10],np.full((10,3),.011),p[:11])=='uncertain'
    z=json.loads((dest/'event_summary.json').read_text());rows=list(csv.DictReader((dest/'events.csv').open(encoding='utf-8-sig')))
    cases=np.load(dest/'event_forecasts.npz')['paths']
    assert len(cases)==len(rows)
    m=imm.get();all_modes=[];counts={}
    for e in json.loads((R/'data_protocol.json').read_text())['episodes']:
        data=np.load(e['path']);u,v,p=(data[k].astype(float) for k in ['commands','states','poses'])
        assert abs(v[:,3:5]).max()<.8 and v[:,5].min()>.10
        for i in e['anchors']:
            label0=classify(p[i-10:i+1],u[i-9:i+1]);seed=e['seed']
            ids=[j for j,q in enumerate(rows) if int(q['seed'])==seed and int(q['index'])==i]
            if label0 not in ['moving','stalled']:
                assert not ids and dict(seed=seed,index=i,initial=label0) in z['excluded'];continue
            assert len(ids)==3
            goal='stalled' if label0=='moving' else 'moving'
            future=u[i+1:i+31];tt,te=score(p[i:i+31],future,goal)
            for j in ids:
                r=rows[j];assert r['initial']==label0 and r['truth_last']==te
                t,end=score(cases[j],future,goal)
                assert r['pred_last']==end
                assert r['pred_s']==('' if t is None else str(t)) and r['truth_s']==('' if tt is None else str(tt))
                code={(True,True):'TP',(False,False):'TN',(True,False):'FN',(False,True):'FP'}[tt!=None,t!=None]
                assert r['classification']==code
                for kind in [r['kind'],'all']:
                    key=(r['model'],kind,code.lower());counts[key]=counts.get(key,0)+1
            h=np.c_[v[i-5:i+1],u[i-5:i+1]]
            state=imm.init(h[None],m)
            x=[];pr=[]
            for a in future:
                state=imm.step(state,m,a[None]);x.append(state[1][0]);pr.append(state[0][0])
                assert (state[2]>0).all()
            x=np.array(x);pr=np.array(pr)
            vel=(pr[:,:,None]*x).sum(1)
            blocks=lambda a:np.convolve(a,np.ones(10)/10,'valid')
            speeds=blocks(np.linalg.norm(vel[:,:2],axis=1))
            still=blocks(np.linalg.norm(x[:,0,:2],axis=1))
            j=np.argmin(speeds)
            all_modes.append(dict(seed=seed,index=i,kind=r['kind'],truth_s=tt,
                min_speed_m_s=speeds[j],max_mean_stationary_prob=max(blocks(pr[:,0])),
                stationary_prob_at_slowest=blocks(pr[:,0])[j],mode_only_speed_m_s=still[j],
                mean_peak_speed_m_s=max(speeds),vx=future[-1,0],vy=future[-1,1],yaw=future[-1,2]))
    for n,d in z['summary'].items():
        for k,a in d.items():
            for c in ['tp','fp','fn','tn']:assert counts.get((n,k,c),0)==a[c]
    write_csv('mode_diagnostic.csv',all_modes)
    q=[r for r in all_modes if r['kind']=='entry' and r['truth_s'] is not None]
    for r in q:print(r['seed'],r['index'],*[round(r[key],4) for key in list(r)[4:]])
    evi=dict(rows=len(rows),displacement_recount=True,actual_entries=len(q),median_min_speed=float(np.median([r['min_speed_m_s'] for r in q])),stationary_mode_only_below=sum(int(r['mode_only_speed_m_s']<.01) for r in q),
        max_p_median=float(np.median([r['max_mean_stationary_prob'] for r in q])),p_majority=sum(int(r['max_mean_stationary_prob']>.5) for r in q))
    print(evi);(R/'evidence/event_audit.json').write_text(json.dumps(evi,indent=2))
if __name__=='__main__':check()
