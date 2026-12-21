"""Separate maintaining an existing stall from predicting a new stall."""
from probes import *
rows=[]
for group in ['near','far','pairs','fresh','test']:
    q=dict(np.load(R/'work'/(group+'.npz')))
    v=np.linalg.norm(q['h'][:,-6:,:2],axis=2).mean(1)
    mask=q['active']
    for regime,ix in [('already_slow',v<.01),('moving_before',v>=.01)]:
        for training in ['base','plus']:
            for kind in ['57','body','long','feet']:
                pp=np.mean([probe(q,kind,training,seed) for seed in (503,504,505)],0)
                keep=mask&ix
                d=classify(q['stalled'][keep],pp[keep]>=.5)
                rows.append(dict(group=group,past=regime,training=training,features=kind,n=int(keep.sum()),**d))
write('prior_speed.csv',rows)
