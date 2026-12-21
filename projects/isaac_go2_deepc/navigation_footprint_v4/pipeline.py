"""Run one or all isolated native navigation trials, without visible consoles."""
from pathlib import Path
import argparse
import json
import socket
import subprocess
import sys
import time
import hashlib
import shutil
from settings import BRIDGE_PORT, ROS_DOMAIN_ID
from layout import SCENARIOS
from footprint import PROFILES,nav_parameters
from missions import MISSIONS

HERE = Path(__file__).resolve().parent
DOCKER = r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
NAME = 'isaac-go2-footprint-v4'
parser = argparse.ArgumentParser()
parser.add_argument('--scenario', default='all', choices=['all']+SCENARIOS)
parser.add_argument('--label', default='development')
parser.add_argument('--gui', action='store_true')
parser.add_argument('--profile',choices=PROFILES,default='measured')
parser.add_argument('--mission',choices=MISSIONS,default='room')
args = parser.parse_args()
HERE.joinpath('work').mkdir(exist_ok=True)


def run(command, **kwargs):
    return subprocess.run(command, creationflags=subprocess.CREATE_NO_WINDOW, check=True, **kwargs)


for scenario in (SCENARIOS if args.scenario == 'all' else [args.scenario]):
    output = HERE/'results'/f'{args.label}_{args.profile}_{scenario}'
    assert not output.exists(), f'Preserve existing results: {output}'
    frozen = HERE/'results'/f'{args.label}_{args.profile}_{scenario}_sources'
    frozen.mkdir(parents=True, exist_ok=False)
    sources = []
    for source in HERE.iterdir():
        if source.is_file() and (source.suffix in ['.py','.yaml','.xml','.sh','.cmd','.json','.txt'] or source.name == 'Dockerfile'):
            shutil.copy2(source, frozen/source.name)
            sources.append({'name':source.name,'sha256':hashlib.sha256(source.read_bytes()).hexdigest()})
    (frozen/'manifest.json').write_text(json.dumps(sources,indent=2)+'\n',encoding='utf-8')
    existing = run([DOCKER,'ps','-a','--filter',f'name=^{NAME}$','--format','{{.Names}}'], capture_output=True, text=True).stdout.strip()
    assert not existing, f'Only this study container must be stopped explicitly before a new trial: {existing}'
    params=HERE/'work'/f'{output.name}_nav2.yaml'
    params.write_text(nav_parameters(args.profile),encoding='utf-8')
    shutil.copy2(params,frozen/'effective_nav2.yaml')
    run([DOCKER,'run','-d','--name',NAME,'-p',f'127.0.0.1:{BRIDGE_PORT}:{BRIDGE_PORT}',
         '-e',f'ROS_DOMAIN_ID={ROS_DOMAIN_ID}',
         '-e',f'NAV_PARAMS=/workspace/work/{params.name}',
         '-v',f'{HERE}:/workspace','isaac-go2-office:v2'],capture_output=True)
    try:
        for _ in range(90):
            try:
                with socket.create_connection(('127.0.0.1',BRIDGE_PORT),timeout=.5):break
            except OSError:time.sleep(1)
        else:raise RuntimeError('Nav2 adapter did not open loopback port')
        command=[sys.executable,'-X','utf8',str(HERE/'run_hidden.py'),'run_navigation.py',
                 '--scenario',scenario,'--output',str(output),'--profile',args.profile,'--mission',args.mission]
        if args.gui:command.append('--gui')
        print('TRIAL_BEGIN',scenario,output,flush=True)
        with (HERE/'work'/f'{output.name}_launcher.log').open('w',encoding='utf-8') as log:
            completed=run(command,cwd=HERE,stdout=log,stderr=subprocess.STDOUT)
        result=json.loads((output/'result.json').read_text(encoding='utf-8'))
        assert not result.get('error'),result.get('error')
        assert result.get('physical_steps',0)>0,'No physical trial was recorded'
        print('TRIAL_RESULT',json.dumps(result),flush=True)
    finally:
        for live, suffix in [('nav2.log','nav2.log'),('run_navigation.log','simulator.log')]:
            if (HERE/'work'/live).exists():
                shutil.copy2(HERE/'work'/live, HERE/'work'/f'{output.name}_{suffix}')
        with (HERE/'work'/f'{output.name}_container.log').open('w',encoding='utf-8') as log:
            subprocess.run([DOCKER,'logs',NAME],stdout=log,stderr=subprocess.STDOUT,
                           creationflags=subprocess.CREATE_NO_WINDOW)
        run([DOCKER,'stop','--time','3',NAME],capture_output=True)
        run([DOCKER,'rm',NAME],capture_output=True)
