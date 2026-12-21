from study import *
def pairs():
    specs=json.loads((R/'paired/data_protocol.json').read_text())['episodes']
    by_target={};rows=[];hist=[];extra=[];future=[];poses=[];y=[]
    for e in specs:
        a=np.load(e['path']);s,c,p,l=[a[k].astype(float) for k in ['states','commands','poses','links']]
        assert np.array_equal(by_target.setdefault(e['seed'],c[105:]),c[105:])
        assert np.max(abs(c[105:]-np.asarray(e['target'])))<1e-6
        q=s[-30:];v=np.linalg.norm(q[:,:2],axis=1).mean();exc=np.linalg.norm(p[-30:,:2]-p[-31,:2],axis=1)
        hist.append(np.column_stack((s,c))[-48:-30]);future.append(c[-30:]);poses.append(p[-31:]);y.append(q)
        yaw=p[:,2:3];cs=np.cos(yaw);sn=np.sin(yaw)
        d=l[:,15:19,:3]-l[:,:1,:3]
        feet=np.stack((cs*d[:,:,0]+sn*d[:,:,1],-sn*d[:,:,0]+cs*d[:,:,1],d[:,:,2]),axis=2)
        extra.append(feet.reshape(len(s),12)[-36:-30])
        rows.append(dict(seed=e['seed'],approach=e['kind'],vx=c[-1,0],vy=c[-1,1],wz=c[-1,2],prior_speed=np.linalg.norm(s[-36:-30,:2],axis=1).mean(),speed=v,actual_m=exc[-1],max_m=exc.max(),stall=bool(v<.01 and exc.max()<.02)))
    write('matched_paths.csv',rows)
    h=np.array(hist);u=np.array(future);d=[h[:,-6:],u,np.array(y),np.array(poses)]
    act,st,mv=masks(d)
    assert act.all() and np.array_equal(st,[r['stall'] for r in rows])
    np.savez(R/'work/pairs.npz',h=h.astype('f'),feet=np.array(extra).astype('f'),u=u.astype('f'),active=act,stalled=st,moving=mv)
    return d,rows
if __name__=='__main__':
    _,rows=pairs()
    for r in rows:print(r['seed'],r['approach'],*[round(float(r[x]),5) for x in ('prior_speed','speed','actual_m','stall')])
