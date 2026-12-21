from pathlib import Path
import json,subprocess,sys,time,argparse
ROOT=Path(__file__).resolve().parent
parser=argparse.ArgumentParser();parser.add_argument('--protocol',default='probe_protocol.json');args=parser.parse_args()
protocol=json.loads((ROOT/args.protocol).read_text())
for index,job in enumerate(protocol['jobs']):
    folder=ROOT/'results'/'probes'/job['name'];spec=ROOT/'work'/(job['name']+'_spec.json')
    spec.write_text(json.dumps(job),encoding='utf-8')
    if (folder/'result.json').exists():
        result=json.loads((folder/'result.json').read_text());assert not result.get('error'),result;continue
    assert not folder.exists(),folder
    print('PROBE',index+1,len(protocol['jobs']),job['name'],flush=True)
    with (ROOT/'work'/(job['name']+'_launch.log')).open('w',encoding='utf-8') as log:
        subprocess.run([sys.executable,'-X','utf8','run_hidden.py','run_probe.py','--scenario','baseline','--mode',job['mode'],
            '--mission','reverse_goal','--seed','8141','--spec',str(spec),'--output',str(folder)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    result=json.loads((folder/'result.json').read_text());assert result['status']=='probed' and not result.get('error'),result
    print('DONE',job['name'],round(result['wall_seconds'],2),flush=True)
print('NATIVE_PROBES_COMPLETE',flush=True)
