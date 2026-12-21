"""Fresh matched trials. Never overwrite an existing result or control hardware."""
from pathlib import Path
import argparse, hashlib, json, shutil, socket, subprocess, sys, time
from configuration import parameters
from settings import BRIDGE_PORT,ROS_DOMAIN_ID

HERE=Path(__file__).resolve().parent
DOCKER=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
NAME='isaac-go2-trace-v7'
parser=argparse.ArgumentParser()
parser.add_argument('--mode',choices=['original','existing','preference','reverse'],required=True)
parser.add_argument('--scenario',choices=['baseline','pulled_chairs','blocked_main'],required=True)
parser.add_argument('--mission',choices=['room','gate_aligned','reverse_near','reverse_goal','lateral_goal'],default='room')
parser.add_argument('--label',required=True)
parser.add_argument('--gui',action='store_true')
args=parser.parse_args()
from freeze import check_frozen
check_frozen(args.label)
output=HERE/'results'/f'{args.label}_{args.mode}_{args.mission}_{args.scenario}'
assert not output.exists(),output
frozen=HERE/'results'/(output.name+'_sources');frozen.mkdir(exist_ok=False)
shutil.copytree(HERE/'critic',frozen/'critic')
shutil.copytree(HERE/'instrumented',frozen/'instrumented')
shutil.copytree(HERE/'upstream',frozen/'upstream')
for f in HERE.iterdir():
    if f.is_file() and (f.suffix in ['.py','.yaml','.xml','.sh','.json','.cmd','.txt','.hpp'] or f.name=='Dockerfile'):
        shutil.copy2(f,frozen/f.name)
(frozen/'effective_nav2.yaml').write_bytes(parameters(args.mode).encode('utf-8'))
check_frozen(args.label,frozen)
(frozen/'manifest.json').write_text(json.dumps({f.relative_to(frozen).as_posix():hashlib.sha256(f.read_bytes()).hexdigest() for f in frozen.rglob('*') if f.is_file()},indent=2))
def run(command,**kwargs):
    return subprocess.run(command,check=True,creationflags=subprocess.CREATE_NO_WINDOW,**kwargs)
existing=run([DOCKER,'ps','-a','--filter',f'name=^{NAME}$','--format','{{.Names}}'],capture_output=True,text=True).stdout.strip()
assert not existing,existing
run([DOCKER,'run','-d','--name',NAME,'-p',f'127.0.0.1:{BRIDGE_PORT}:{BRIDGE_PORT}',
     '-e',f'ROS_DOMAIN_ID={ROS_DOMAIN_ID}','-e','OMP_NUM_THREADS=1',
     '-e',f'GO2_MPPI_TRACE_DIR=/workspace/results/{output.name}_optimizer',
     '-e',f'NAV_PARAMS=/workspace/results/{frozen.name}/effective_nav2.yaml',
     '-v',f'{HERE}:/workspace','isaac-go2-trace:v7'],capture_output=True)
try:
    for _ in range(90):
        try:
            with socket.create_connection(('127.0.0.1',BRIDGE_PORT),timeout=.5):break
        except OSError:time.sleep(1)
    else:raise RuntimeError('Nav2 adapter not ready')
    command=[sys.executable,'-X','utf8',str(HERE/'run_hidden.py'),'run_navigation.py',
             '--mode',args.mode,'--scenario',args.scenario,'--mission',args.mission,'--output',str(output)]
    if args.gui:command.append('--gui')
    print('BEGIN',output.name,flush=True)
    with (HERE/'work'/(output.name+'_launcher.log')).open('w',encoding='utf-8') as log:
        run(command,cwd=HERE,stdout=log,stderr=subprocess.STDOUT)
    result=json.loads((output/'result.json').read_text(encoding='utf-8'))
    assert not result.get('error'),result.get('error')
    print('RESULT',json.dumps(result),flush=True)
finally:
    try:
        with (HERE/'work'/(output.name+'_live_controller.yaml')).open('w',encoding='utf-8') as log:
            try:
                diagnostic=subprocess.run([DOCKER,'exec',NAME,'bash','-lc','source /opt/ros/jazzy/setup.bash; ros2 param dump --no-daemon --spin-time 3 --timeout 8 /controller_server'],stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW,timeout=30)
                log.write('\n# diagnostic_exit_code: '+str(diagnostic.returncode)+'\n')
            except subprocess.TimeoutExpired:
                log.write('\n# diagnostic_timeout_s: 30\n')
        for live,name in [('nav2.log','nav2.log'),('run_navigation.log','simulator.log')]:
            if (HERE/'work'/live).exists():shutil.copy2(HERE/'work'/live,HERE/'work'/(output.name+'_'+name))
        with (HERE/'work'/(output.name+'_container.log')).open('w',encoding='utf-8') as log:
            subprocess.run([DOCKER,'logs',NAME],stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
    finally:
        try:run([DOCKER,'stop','--time','3',NAME],capture_output=True)
        finally:run([DOCKER,'rm',NAME],capture_output=True)
