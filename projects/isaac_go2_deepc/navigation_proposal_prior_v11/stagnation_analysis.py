from pathlib import Path
import json,math
from analyze import read_rows
from stall_metrics import blocks as measure_blocks
R=Path(__file__).resolve().parent;p=json.loads((R/'protocol.json').read_text());out=[]
for t in p['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";folder=R/'results'/name;rows=read_rows(folder/'trace.csv');result=json.loads((folder/'result.json').read_text());goal_time=result['goal_time'];start=next(i for i,r in enumerate(rows) if r['t']>goal_time+1e-8);blocks=[];longest=streak=0
    blocks,longest=measure_blocks(rows,goal_time)
    first_reverse=None
    for i in range(start,len(rows)-2):
        if all(rows[j]['vx']<=-.02 for j in range(i,i+3)):first_reverse=rows[i]['t']-goal_time;break
    out.append(dict(trial=name,mode=t['mode'],mission=t['mission'],seed=t['seed'],progress_stall_s=sum(b['progress_stall'] for b in blocks),translation_stall_s=sum(b['translation_stall'] for b in blocks),longest_translation_stall_s=longest,first_body_reverse_onset_s=first_reverse,blocks=blocks))
(R/'results/stagnation.json').write_text(json.dumps(dict(definition=p['stall_definition'],trials=out),indent=2),encoding='utf-8');print('STAGNATION_ANALYZED',len(out))
