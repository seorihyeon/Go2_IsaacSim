"""Paired single-process C++ replay after physics trials. No controller/server or gzip in clock."""
from models import *
from trace_io import candidates,read
from response_numpy import model
import subprocess,csv
def prepare():
    jobs=[]
    for i,seed in enumerate([9761,9762,9763]):
        folder=R/'results'/f'test{seed}_imm_structured_reverse_near_baseline_optimizer'
        frames=sorted(folder.glob('*.bin.gz'),key=lambda p:int(p.name.split('_')[1].split('.')[0]))
        for j,f in enumerate([frames[0],frames[len(frames)//2]]):
            a=read(f)['arrays']
            idx=2*i+j
            with (R/f'work/bank{idx}.dat').open('wb') as out:
                a['physical_history'].astype('<d').tofile(out)
                a['metadata'].ravel()[:3].astype('<d').tofile(out)
                candidates(a).transpose(2,0,1).astype('<f').tofile(out)
            jobs.append(dict(bank=idx,path=f.relative_to(R).as_posix(),sha256=sha(f),seed=seed))
    (R/'evidence/bench_inputs.json').write_text(json.dumps(jobs,indent=2))
    return jobs
def bench():
    jobs=prepare()
    script=['set -eu','g++ -std=c++17 -O3 -mno-avx512f -msse4.2 -mavx2 -mfma -ffp-contract=fast -ffast-math -mtune=generic time_predict.cpp -o /tmp/bench']
    for rep in range(2):
        for rec in jobs:
            i=rec['bank'];order=names[i%4:]+names[:i%4]
            for n in (order if rep==0 else order[::-1]):
                script.append(f'GO2_ARX_MODEL={n} /tmp/bench work/bank{i}.dat work/out_{i}_{n}.dat')
    (R/'work/run_bench.sh').write_bytes(('\n'.join(script)+'\n').encode())
    image=json.loads((R/'protocol.json').read_text())['image_id']
    result=subprocess.check_output(['docker','run','--rm','--network','none','-v',str(R)+':/measure','-w','/measure',image,'bash','work/run_bench.sh'],text=True,creationflags=subprocess.CREATE_NO_WINDOW)
    lines=result.strip().splitlines()
    assert len(lines)==2*6*4*6
    times={n:[] for n in names};checks={}
    with (R/'results/paired_time.csv').open('w',newline='') as fh:
        w=csv.writer(fh);w.writerow(['round','bank','model','repeat','ms','checksum','warmup'])
        for k,line in enumerate(lines):
            a,b,c,d=line.split(',');n=names[int(a)-2];i=(k//24)%6
            assert int(b)==k%6 and float(c)>0
            checks.setdefault((i,n),set()).add(float(d))
            w.writerow([k//144,i,n,b,c,d,int(b)==0])
            if int(b)>0:times[n].append(float(c))
    assert len(checks)==24 and all(len(x)==1 for x in checks.values())
    parity={}
    for rec in jobs:
        i=rec['bank'];a=read(R/rec['path'])['arrays']
        for n in names:
            bank=candidates(a)[:,np.minimum(np.arange(30)+1,29)]
            path,y=rollout(a['physical_history'].reshape(6,9),bank,a['metadata'].ravel()[:3],2,model(n))
            cpp=np.fromfile(R/f'work/out_{i}_{n}.dat','<f').reshape(6,2000,30).transpose(1,2,0)
            delta=np.abs(cpp-np.concatenate([y[:,:,:3],path],axis=2))
            assert delta.max()<5e-5,(n,delta.max())
            parity[f'{i}_{n}']=float(delta.max())
            if n=='branch':
                from mode_paths import branches
                q,_=branches(a['physical_history'].reshape(6,9),bank,a['metadata'].ravel()[:3],model(n))
                cpp_q=np.fromfile(R/f'work/out_{i}_{n}.dat.modes','<f').reshape(3,2000,30,6).transpose(1,2,0,3)
                dx=float(np.abs(cpp_q-q).max())
                assert dx<5e-5,dx
                parity[f'{i}_all_modes']=dx
    summary={n:dict(n=len(t),median=float(np.median(t)),p95=float(np.quantile(t,.95)),low=min(t),high=max(t)) for n,t in times.items()}
    (R/'results/paired_time.json').write_text(json.dumps(dict(summary=summary,max_delta=parity),indent=2))
    print(summary,flush=True)
if __name__=='__main__':bench()
