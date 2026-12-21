"""Only launch unattempted trials in isolated ROS domains. Preserve partial runs."""
import os,sys,subprocess,json,time,threading,concurrent.futures as cf
from models import R,sha,names,np
from freeze import check
from configuration import parameters
docker=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
flags=subprocess.CREATE_NO_WINDOW
def cli(*args):return subprocess.check_output([docker,*args],creationflags=flags,text=True).strip()
def freeze():
    image=cli('image','inspect','isaac-go2-arx:v14','--format','{{.Id}}')
    files=cli('run','--rm','isaac-go2-arx:v14','bash','-lc','sha256sum /tmp/go2_sync/instrumented/* /tmp/go2_sync/CMakeLists.txt')
    actual={x.split()[1].split('go2_sync/')[-1]:x.split()[0] for x in files.splitlines()}
    assert all(sha(R/path)==value for path,value in actual.items())
    assert all('instrumented/'+p.name in actual for p in (R/'instrumented').iterdir() if p.is_file())
    frozen={p.name:sha(p) for p in R.iterdir() if p.is_file() and p.suffix in ['.py','.json','.hpp','.cmd','.xml','.sh','.yaml'] and p.name!='protocol.json'}
    trials=[]
    for j,seed in enumerate([9141,9142,9143]):
        for k,mission in enumerate(['reverse_near','reverse_goal','lateral_goal']):
            for i in range(4):
                arm=names[(i+j+k)%4]
                label='test'+str(seed)+'_'+arm
                name=label+'_structured_'+mission+'_baseline'
                trials.append(dict(seed=seed,mission=mission,arm=arm,name=name,label=label,lane=len(trials)%3))
    plan=dict(trials=trials,image_id=image,frozen_source_sha256={**frozen,**actual},
        nav2_sha256=__import__('hashlib').sha256(parameters('structured').encode()).hexdigest(),
        analysis='Primary strict25=legacy arrival AND strict stop AND final distance<=.25. Also operational success; report safety separately. Fresh response: stride5, k>=24, mean planar speed<.01 and max excursion<.02, active requests>=.03 on >=80% of steps. Same rule on prediction. Errors endpoint at .1/1/3s, all windows; validation-only weighted recursive selection. No retuning.',
        command_seeds=[24101+i for i in range(12)],sampler='v13 structured weighted mean + SG; shared first candidate bank per paired seed and mission; no post-result model changes')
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
        subprocess.run([sys.executable,'-X','utf8','pipeline.py','--label',t['label'],'--mode','structured','--mission',t['mission'],'--scenario','baseline','--seed',str(t['seed'])],env=env,cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=flags)
    r=json.loads((R/'results'/name/'result.json').read_text())
    print('FINISH',time.ctime(),name,r['status'],r['wall_seconds'],flush=True)
def lane_run(i,plan):
    time.sleep(i*6)
    for t in plan['trials']:
        if t['lane']==i:run(t,i)
if __name__=='__main__':
    plan=json.loads((R/'protocol.json').read_text()) if (R/'protocol.json').exists() else freeze()
    check('begin')
    with cf.ThreadPoolExecutor(3) as pool:
        tasks=[pool.submit(lane_run,i,plan) for i in range(3)]
        for job in cf.as_completed(tasks):job.result()
    print('COMPLETE',flush=True)
