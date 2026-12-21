"""Physical fresh command sequence predictions, paired across all models."""
from models import *
from response_numpy import model
import csv
def quant(values):
    if not len(values):return None
    return dict(n=len(values),median=float(np.median(values)),p90=float(np.quantile(values,.9)),rmse=float(np.mean(np.square(values))**.5))
def classify(truth,pred):
    tp=int(sum(truth&pred));fp=int(sum(~truth&pred));fn=int(sum(truth&~pred));tn=int(sum(~truth&~pred))
    rat=lambda a,b:a/b if b else None
    return dict(tp=tp,fp=fp,fn=fn,tn=tn,accuracy=rat(tp+tn,len(truth)),sensitivity=rat(tp,tp+fn),specificity=rat(tn,tn+fp),precision=rat(tp,tp+fp),f1=rat(2*tp,2*tp+fp+fn),balanced=(tp/(tp+fn)+tn/(tn+fp))/2 if tp+fn and tn+fp else None)
def evaluate():
    episodes=json.loads((R/'data_protocol.json').read_text())['episodes']
    assert len(episodes)==12
    meta=[];rows=[];audit=[]
    for e in episodes:
        f=Path(e['path'])
        info=json.loads((f.parent/'result.json').read_text())
        assert info['fallen_after_settle']==0 and info['physics_steps']==20*len(e['commands'])
        u=np.load(f)['commands']
        assert np.all(abs(np.diff(u,axis=0))<=[.060001,.040001,.150001]) and np.all(np.linalg.norm(u[:,:2],axis=1)<=.300001)
        assert np.all(u>=[-.150001,-.200001,-.700001]) and np.all(u<=[.300001,.200001,.700001])
        d=windows(e,5)
        audit.append(dict(seed=e['seed'],samples=len(u),windows=len(d[-1]),sha256=sha(f)))
        meta.extend([(e['seed'],e['family'],int(k)) for k in d[-1]])
        rows.append(d[:4])
    h,u,y,p=[np.concatenate(z) for z in zip(*rows)]
    active=(np.linalg.norm(u[:,:,:2],axis=2)>=.03).mean(1)>=.8
    stop=stationary(y,p)
    moving=(np.linalg.norm(y[:,:,:2],axis=2).mean(1)>.03)&(np.linalg.norm(p[:,-1,:2]-p[:,0,:2],axis=1)>=.06)
    result=dict(episodes=audit,windows=len(y),active=int(sum(active)),stationary=int(sum(stop)),stalled=int(sum(active&stop)),models={})
    with (R/'results/prediction_windows.csv').open('w',newline='') as fh:
        writer=csv.writer(fh);writer.writerow(['model','seed','family','k','active','stationary','pred_stationary','mean_speed','pred_speed','max_excursion','pred_excursion','e01_m','e1_m','e3_m','yaw3_rad'])
        for name in names:
            path,s=rollout(h,u,p[:,0],2,model(name))
            assert np.isfinite(path).all()
            est=np.concatenate([p[:,:1],path],axis=1)
            guess=stationary(s,est)
            err=np.linalg.norm(path[:,:,:2]-p[:,1:,:2],axis=2)
            dy=path[:,-1,2]-p[:,-1,2];yaw=abs(np.arctan2(np.sin(dy),np.cos(dy)))
            speed=lambda z:np.linalg.norm(z[:,:,:2],axis=2).mean(1)
            excursion=lambda z:np.linalg.norm(z[:,1:,:2]-z[:,:1,:2],axis=2).max(1)
            cols=[active,stop,guess,speed(y),speed(s),excursion(p),excursion(est),err[:,0],err[:,9],err[:,29],yaw]
            for tag,z in zip(meta,zip(*cols)):writer.writerow([name,*tag,*z])
            one=dict(xy={str(n):quant(err[:,n-1]) for n in [1,10,30]},yaw3=quant(yaw),stall=classify(stop[active],guess[active]),all_stationary=classify(stop,guess),stall_error=quant(err[active&stop,-1]),moving_error=quant(err[moving,-1]),by_episode={})
            for e in episodes:
                ix=np.array([tag[0]==e['seed'] for tag in meta]);mask=active&ix
                one['by_episode'][e['seed']]=dict(xy3=quant(err[ix,-1]),stall=classify(stop[mask],guess[mask]))
            result['models'][name]=one
            print(name,one['xy']['30'],one['stall'],one['stall_error'])
    (R/'results/predictions.json').write_text(json.dumps(result,indent=2))
if __name__=='__main__':evaluate()
