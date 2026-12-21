"""Only launch unattempted trials in isolated ROS domains. Preserve partial runs."""
import os,sys,subprocess,json,time,threading,concurrent.futures as cf
from models import R,sha,names,np
from freeze import check
from configuration import parameters
docker=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
flags=subprocess.CREATE_NO_WINDOW
def cli(*args):return subprocess.check_output([docker,*args],creationflags=flags,text=True).strip()
def freeze():
    image=cli('image','inspect','isaac-go2-modecost:v17','--format','{{.Id}}')
    files=cli('run','--rm','isaac-go2-modecost:v17','bash','-lc','sha256sum /tmp/go2_sync/instrumented/* /tmp/go2_sync/CMakeLists.txt')
    actual={x.split()[1].split('go2_sync/')[-1]:x.split()[0] for x in files.splitlines()}
    assert all(sha(R/path)==value for path,value in actual.items())
    assert all('instrumented/'+p.name in actual for p in (R/'instrumented').iterdir() if p.is_file())
    frozen={p.name:sha(p) for p in R.iterdir() if p.is_file() and p.suffix in ['.py','.json','.hpp','.cmd','.xml','.sh','.yaml'] and p.name!='protocol.json'}
    trials=[]
    from layout import SCENARIOS
    for seed,scenario,kind in [(k,s,'room') for k in (9871,9872) for s in SCENARIOS]+[(9873,'baseline','hold')]:
        label=f'{kind}{seed}_piece'
        trials.append(dict(seed=seed,mission='room',scenario=scenario,arm='piece',name=label+'_refit_room_'+scenario,label=label,lane=0,kind=kind))
    from observation_noise import SETTINGS,streams
    origin=R.parent/'navigation_room_piecewise_v18'
    ref=json.loads((origin/'protocol.json').read_text())
    assert image==ref['image_id'] and trials==ref['trials']
    assert all(sha(R/k)==sha(origin/k) for k in ['layout.py','coefficients.json','configuration.py','controller_contract.json','geometry_profiles.json','nav_server.py','recovery.py','navigate.xml','scanner.py'])
    for t in trials:t['streams']=streams(t['seed'],t['scenario'])
    plan=dict(trials=trials,image_id=image,observation_noise=SETTINGS,reference=origin.name,reference_protocol_sha256=sha(origin/'protocol.json'),frozen_source_sha256={**frozen,**actual},
        nav2_sha256=__import__('hashlib').sha256(parameters('refit').encode()).hexdigest(),
        analysis='No rear preference. Primary: free goal within 35 cm with confirmed stop and geometry checks. Also report final <=25 cm. Two seeds per layout; 9873 held 4.5s at launch separately.',
        sampler='v17 refit policy: 450 equally repeated grid commands and 1550 correlated-noise slots. 180 positive, 180 negative, 90 zero vx grid slots. No direction critic.')
    with (R/'protocol.json').open('x') as f:json.dump(plan,f,indent=2)
    return plan
def run(t,lane):
    env=dict(os.environ,GO2_LANE=str(lane))
    name=t['name']
    if (R/'results'/name/'result.json').exists():
        r=json.loads((R/'results'/name/'result.json').read_text());assert 'error' not in r and r['status']!='error'
        print('EXISTING',name,flush=True);return
    check(t['label'])
    print('START',time.ctime(),lane,name,flush=True)
    with (R/'work'/(name+'_pipeline.log')).open('x',encoding='utf8') as log:
        subprocess.run([sys.executable,'-X','utf8','pipeline.py','--label',t['label'],'--mode','refit','--mission',t['mission'],'--scenario',t['scenario'],'--seed',str(t['seed'])],env=env,cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=flags)
    r=json.loads((R/'results'/name/'result.json').read_text())
    print('FINISH',time.ctime(),name,r['status'],r['wall_seconds'],flush=True)
if __name__=='__main__':
    plan=json.loads((R/'protocol.json').read_text()) if (R/'protocol.json').exists() else freeze()
    check('begin')
    for t in plan['trials']:run(t,0)
    print('COMPLETE',flush=True)
