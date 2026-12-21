"""Independent physical-window and controller-contract audit; preserve all scheduled runs."""
from models import *
from trace_io import read,META
from freeze import check
from predict_eval import classify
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
            assert a['arx_model_id'].item()==names.index(t['arm'])
            assert a['candidate_vx'].shape==(2000,30)
            noise.add(tuple(a['noise_hash'].ravel().astype(int).tolist()))
            n+=1
        assert n==json.loads((R/'results'/name/'selection_audit.json').read_text())['summary']['optimizer_frames']
        records.append(dict(name=name,frames=n,noise_batches=len(noise),yaml_match=True,critic_bytes_identical=True))
    (R/'evidence/runtime.json').write_text(json.dumps(records,indent=2))
    print('CHECKED',len(records),sum(r['frames'] for r in records))
def independent_prediction_check():
    data={e['seed']:np.load(e['path']) for e in json.loads((R/'data_protocol.json').read_text())['episodes']}
    table=list(csv.DictReader((R/'results/prediction_windows.csv').open()))
    old=json.loads((R/'results/predictions.json').read_text())
    coef=json.loads((R/'coefficients.json').read_text())
    m={k:np.array(v) for k,v in json.loads((R/'response_model.json').read_text()).items()}
    maxerr=0.;verified=0
    for n in names:
        pairs=[]
        rows=[r for r in table if r['model']==n]
        assert len(rows)==old['windows']
        for j,r in enumerate(rows):
            e=data[int(r['seed'])];k=int(r['k']);p=e['poses'][k:k+31];s=e['states'][k-5:k+31].astype(float);u=e['commands'][k-5:k+31].astype(float)
            actual=math.fsum(math.dist(a[:2],b[:2]) for a,b in zip(p,p[1:]))/3.<.01 and max(math.dist(a[:2],p[0,:2]) for a in p)<.02
            active=sum(math.hypot(*a[:2])>=.03 for a in u[6:])>=24
            assert (r['active']=='True')==active and (r['stationary']=='True')==actual
            if active:pairs.append((actual,r['pred_stationary']=='True'))
            if j%13!=0:continue
            hist=s[:6].tolist();x,y,theta=p[0];exc=dist=0.
            for step in range(6,36):
                cmd=u[step];cmds=u[step-6:step+1]/m['uscale'];v=[]
                for prev,c in zip(hist[-6:],cmds):
                    v.extend((prev-m['mean'])/m['scale']);v.extend(c)
                v.extend(cmds[-1])
                if n=='mlp':
                    for i in [0,2,4]:v=np.tanh(m[f'layers.{i}.weight']@v+m[f'layers.{i}.bias'])
                    pred=m['center']+m['radius']*v
                else:
                    g=0
                    if n=='poly':
                        for a,b,c in cmds:v.extend((a*a,a*b,a*c,b*b,b*c,c*c))
                    if n=='piece':
                        a,b,c=cmd;l,f,w=coef[n]['gate']
                        if a>=-.01:g=4
                        elif abs(c)>=w:g=3
                        elif abs(b)>=f:g=2
                        elif a<=l:g=1
                    pred=np.array(coef[n]['coef'][g]).T@np.array(v+[1.])
                hist.append(pred)
                a,b,w=pred[:3];theta+=w/10
                x+=(a*math.cos(theta)-b*math.sin(theta))/10
                y+=(b*math.cos(theta)+a*math.sin(theta))/10
                dist+=math.hypot(a,b)/10;exc=max(exc,math.dist((x,y),p[0,:2]))
                if step in [6,15,35]:
                    key={6:'e01_m',15:'e1_m',35:'e3_m'}[step]
                    maxerr=max(maxerr,abs(math.dist((x,y),p[step-5,:2])-float(r[key])))
            assert (dist<.03 and exc<.02)==(r['pred_stationary']=='True')
            verified+=1
        for a,b,key in [(1,1,'tp'),(1,0,'fn'),(0,1,'fp'),(0,0,'tn')]:assert pairs.count((a,b))==old['models'][n]['stall'][key]
    assert maxerr<1e-7
    print('CHECK',verified,maxerr)
    (R/'evidence/independent.json').write_text(json.dumps(dict(full_labels=len(table),sampled_recursive_windows=verified,max_xy_delta=maxerr),indent=2))
if __name__=='__main__':
    independent_prediction_check()
    if '--predict' not in __import__('sys').argv:checks()
