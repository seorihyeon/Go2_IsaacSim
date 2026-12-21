"""Independent physical-window and controller-contract audit; preserve all scheduled runs."""
from models import *
from trace_io import read,META
from freeze import check

import csv,math,re
def checks():
    check('quality')
    plan=json.loads((R/'protocol.json').read_text())
    records=[]
    mapping={'dt':'model_dt','temperature':'temperature','gamma':'gamma','ax_max':'ax_max','ax_min':'ax_min','ay_max':'ay_max','ay_min':'ay_min','az_max':'az_max','vx_min':'vx_min','vx_max':'vx_max','vy_max':'vy_max','wz_max':'wz_max','std_vx':'vx_std','std_vy':'vy_std','std_wz':'wz_std'}
    for t in plan['trials']:
        name=t['name'];src=R/'results'/(name+'_sources')
        text=(src/'effective_nav2.yaml').read_text();expected={}
        for field,key in mapping.items():
            matches=re.findall(r'^\s*'+key+r':\s*([-+.0-9]+)\s*$',text,re.M)
            assert len(matches)==1
            expected[field]=float(matches[0])
        n=0;noise=set()
        for file in (R/'results'/(name+'_optimizer')).glob('*.gz'):
            a=read(file)['arrays'];metadata=dict(zip(META,a['metadata'].ravel()))
            assert all(abs(float(metadata[k])-v)<5e-7 for k,v in expected.items())
            assert a['critic_total'].tobytes()==a['total_cost'].tobytes()
            assert a['arx_model_id'].item()==names.index(t['arm'])+2
            assert a['candidate_vx'].shape==(2000,30)
            noise.add(tuple(a['noise_hash'].ravel().astype(int).tolist()))
            n+=1
        assert n==json.loads((R/'results'/name/'selection_audit.json').read_text())['summary']['optimizer_frames']
        records.append(dict(name=name,frames=n,noise_batches=len(noise),yaml_match=True,critic_bytes_identical=True))
    (R/'evidence/runtime.json').write_text(json.dumps(records,indent=2))
    print('CHECKED',len(records),sum(r['frames'] for r in records))
if __name__=='__main__':checks()
