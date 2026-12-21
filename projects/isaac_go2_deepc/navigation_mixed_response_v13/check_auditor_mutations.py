"""Verify the auditor distinguishes plausible bad model/proposal/selection states."""
from pathlib import Path
import json,copy
import verify_v13 as v
from trace_io import read,seq,sg,np
from response_numpy import load
R=Path(__file__).resolve().parent;out=[]
for mode in ['structured','best']:
    name=f'pilot8850_{mode}_reverse_near_baseline';record=json.loads((R/'results'/(name+'_sync.json')).read_text());obs={o['id']:o for o in record['observations']};res={int(r['values'][0]):r['values'] for r in record['results']}
    paths=sorted((R/'results'/(name+'_optimizer')).glob('*.gz'),key=lambda p:int(p.name.split('_')[1].split('.')[0]));chosen=None
    for path in paths:
        frame=read(path);a=frame['arrays'];selected=int(a['candidate_selection'].ravel()[0]);key=int(a['sync'].ravel()[0])
        if int(a['selection'].ravel()[2])!=0 or selected==100:continue
        if mode=='best' and np.max(abs(sg(seq(a,'post_sg'),a['history_before'])-seq(a,'post_sg')))<.001:continue
        chosen=(path,frame,key);break
    assert chosen,mode;path,frame,key=chosen;raw=v.C_MODES[mode]['raw_id'];original_read=v.read
    names=['correct','middle_repeat','old_model']+(['best_sg_applied'] if mode=='best' else [])
    for mutation in names:
        f=copy.deepcopy(frame);model=load(1)
        if mutation=='middle_repeat':f['arrays']['candidate_vx'][100,5]+=.001
        if mutation=='old_model':model=load(0)
        if mutation=='best_sg_applied':
            s=sg(seq(f['arrays'],'post_sg'),f['arrays']['history_before'])
            for i,k in enumerate(['vx','vy','wz']):f['arrays']['post_sg_'+k]=s[:,i].astype(np.float32).reshape(f['arrays']['post_sg_'+k].shape)
        v.read=lambda _:f
        rejected=False
        try:v.verify_frame(path,obs[key],res[key],model,raw)
        except AssertionError:rejected=True
        finally:v.read=original_read
        assert rejected==(mutation!='correct'),(mode,mutation,rejected)
        out.append(dict(mode=mode,mutation=mutation,frame=path.name,correct_passed=not rejected if mutation=='correct' else None,bad_state_rejected=rejected if mutation!='correct' else None));print('AUDITOR_MUTATION',mode,mutation,'rejected' if rejected else 'passed',flush=True)
(R/'evidence/auditor_mutations.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
