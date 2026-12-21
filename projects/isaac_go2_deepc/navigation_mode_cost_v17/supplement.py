"""Post-hoc diagnostics only. Reuse complete, non-overlapping 3s blocks of active commands in the actual closed-loop traces."""
from events import *
from collections import defaultdict
def episode_bootstrap():
    t=list(csv.DictReader((dest/'events_per_seed.csv').open(encoding='utf-8-sig')))
    idx=np.random.default_rng(20261212).integers(0,12,(10000,12))
    out={}
    for kind in ['entry','exit','all']:
        scores={}
        for n in ['piece','mlp','imm']:
            q=np.array([[sum(int(a[k]) for a in t if a['model']==n and (kind=='all' or a['kind']==kind) and int(a['seed'])==i) for k in ('tp','tn','n')] for i in range(47301,47313)])
            tp,tn,den=q[idx].sum(1).T
            scores[n]=(tp+tn)/np.maximum(den,1)
            assert (den>0).all()
        out[kind]={n:np.quantile(100*(scores['imm']-scores[n]),[.025,.975]).tolist() for n in ['piece','mlp']}
    (dest/'accuracy_bootstrap.json').write_text(json.dumps(out,indent=2));print(out)
def closed_loop():
    mods={n:model(n) for n in ['piece','mlp','imm']}
    frames=[]
    for t in json.loads((R/'protocol.json').read_text())['trials']:
        f=dest/t['name']
        if not (f/'selection_audit.json').exists():continue
        goal=json.loads((f/'result.json').read_text())['goal_time']
        rows=list(csv.DictReader((f/'trace.csv').open()))
        def extract(keys):return np.array([[float(r[k]) for k in keys.split()] for r in rows])
        p=extract('x y yaw');u=extract('applied_vx applied_vy applied_wz');s=extract('vx vy wz roll pitch height')
        k0=next(i for i,r in enumerate(rows) if float(r['t'])>=goal-1e-6)
        for k in range(k0,len(rows)-30,30):
            cmd=u[k+1:k+31];actual=p[k:k+31];h=np.c_[s[k-5:k+1],u[k-5:k+1]]
            if not all(r['sync_kind']=='fresh' and float(r['sync_status'])==0 and float(r['goal_distance'])>.25 for r in rows[k:k+30]):continue
            if (np.linalg.norm(cmd[:,:2],axis=1)>=.03).sum()<24:continue
            speed=np.linalg.norm(s[k+1:k+31,:2],axis=1).mean()
            actual_distance=np.linalg.norm(actual[-1,:2]-actual[0,:2])
            stall=speed<.01 and np.linalg.norm(actual[:,:2]-actual[0,:2],axis=1).max()<.02
            for n,m in mods.items():
                path,y=rollout(h,cmd,p[k],2,m)
                pr=imm.simulate(h[None],cmd[None],p[k:k+1],mods['imm'],True)[-1][0]
                frames.append(dict(run=t['name'],seed=t['seed'],mission=t['mission'],controller=t['arm'],model=n,t0=round(float(rows[k]['t'])-goal,1),stalled=stall,
                                   actual_m=actual_distance,actual_speed=speed,pred_m=np.linalg.norm(path[-1,:2]-p[k,:2]),xy_error=np.linalg.norm(path[-1,:2]-actual[-1,:2]),
                                   predicted_speed=np.linalg.norm(y[:,:2],axis=1).mean(),imm_initial=pr[0,0],imm_3s=pr[-1,0],vx=cmd[:,0].mean(),vy=cmd[:,1].mean(),wz=cmd[:,2].mean()))
    if frames:write_csv('applied_windows.csv',frames)
    print('blocks',len(frames)//3)
    for r in frames:
        if r['stalled'] and r['model']=='imm':print(r['run'],r['t0'],*[round(r[k],5) for k in ('actual_m','pred_m','imm_initial','imm_3s','vx','vy','wz')])
if __name__=='__main__':episode_bootstrap();closed_loop()
