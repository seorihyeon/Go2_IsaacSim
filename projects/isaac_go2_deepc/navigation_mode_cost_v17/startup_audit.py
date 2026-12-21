"""Do not mix interrupted runs with the scheduled controller table."""
from pathlib import Path
from analyze import read_rows
import numpy as np,json,math
from stall_metrics import blocks
from events import R,write_csv
def compare():
    name='test9761_imm_structured_reverse_near_baseline';rows=[]
    for d in ['render_interruption','render_interruption2','complete']:
        base=R if d=='complete' else R/'evidence'/d
        tag=base/'results'/name
        r=read_rows(tag/'trace.csv');p=read_rows(tag/'physics_trace.csv')
        a=json.loads((tag/'result.json').read_text())
        assert r[29]['t']==3 and r[29]['state']=='active' and r[28]['state']=='idle'
        b,longest=blocks(r,3.)
        rows.append(dict(run=d,state=r[-1]['state'],navigation_s=round(r[-1]['t']-3,1),last_m=math.dist([p[-1]['x'],p[-1]['y']],a['goal_xy']),stall_s=sum(x['translation_stall'] for x in b),longest_s=longest,physics_frames=len(p)))
    write_csv('startup_comparison.csv',rows)
    print(rows)
if __name__=='__main__':compare()
