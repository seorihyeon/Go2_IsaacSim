from pathlib import Path
import argparse,json,hashlib,shutil,socket,subprocess,sys,time
from configuration import parameters
from control import MODES,MODE_IDS
from settings import LANE,BRIDGE_PORT,ROS_DOMAIN_ID
from freeze import check
HERE=Path(__file__).resolve().parent
DOCKER=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
NAME='isaac-go2-room-v19-'+str(LANE)
p=argparse.ArgumentParser();p.add_argument('--label',required=True);p.add_argument('--mode',choices=MODES,required=True)
p.add_argument('--mission',choices=['reverse_near','reverse_goal','lateral_goal','room'],required=True)
p.add_argument('--scenario',choices=['baseline','pulled_chairs','blocked_main'],default='baseline');p.add_argument('--seed',type=int,required=True)
p.add_argument('--probe',action='store_true')
p.add_argument('--no-critic-shadow',action='store_true')
p.add_argument('--critic-audit',action='store_true')
args=p.parse_args();check(args.label)
model=args.label.split('_')[-1]
assert model=='piece' and args.mode=='refit' and args.mission=='room'

if args.no_critic_shadow:assert args.label.startswith('pilot')
if args.critic_audit:assert args.label.startswith('pilot')
if not args.label.startswith('pilot'):
    image=subprocess.run([DOCKER,'image','inspect','isaac-go2-modecost:v17','--format','{{.Id}}'],capture_output=True,text=True,check=True,creationflags=subprocess.CREATE_NO_WINDOW).stdout.strip()
    assert image==json.loads((HERE/'protocol.json').read_text())['image_id'],'Image changed after freeze'
name=f'{args.label}_{args.mode}_{args.mission}_{args.scenario}';folder=HERE/'results'/name;assert not folder.exists()
source=HERE/'results'/(name+'_sources');source.mkdir(exist_ok=False)
for sub in ['instrumented','upstream']:shutil.copytree(HERE/sub,source/sub)
for f in HERE.iterdir():
    if f.is_file() and (f.suffix in ['.py','.json','.yaml','.xml','.txt','.hpp','.sh','.cmd','.cpp'] or f.name=='Dockerfile'):shutil.copy2(f,source/f.name)
(source/'effective_nav2.yaml').write_bytes(parameters(args.mode).encode());check(args.label,source)
(source/'manifest.json').write_text(json.dumps({f.relative_to(source).as_posix():hashlib.sha256(f.read_bytes()).hexdigest() for f in source.rglob('*') if f.is_file()},indent=2),encoding='utf-8')
def run(command,**kw):return subprocess.run(command,check=True,creationflags=subprocess.CREATE_NO_WINDOW,**kw)
assert not run([DOCKER,'ps','-a','--filter',f'name=^{NAME}$','--format','{{.Names}}'],capture_output=True,text=True).stdout.strip()
run([DOCKER,'run','-d','--name',NAME,'-p',f'127.0.0.1:{BRIDGE_PORT}:{BRIDGE_PORT}',
     '-e',f'GO2_ARX_MODEL={model}','-e',f'GO2_LANE={LANE}','-e',f'ROS_DOMAIN_ID={ROS_DOMAIN_ID}','-e','OMP_NUM_THREADS=1','-e',f'GO2_NOISE_SEED={args.seed}',
     '-e',f'GO2_DUPLICATE_PROBE={int(args.probe)}',
     '-e',f'GO2_CRITIC_SHADOW={0 if args.no_critic_shadow else 1}',
     *(['-e','GO2_CRITIC_AUDIT=1'] if args.critic_audit else []),
     '-e',f'GO2_SELECT_MODE={MODE_IDS[args.mode]}','-e',f'GO2_MPPI_TRACE_DIR=/workspace/results/{name}_optimizer',
     '-e',f'NAV_PARAMS=/workspace/results/{source.name}/effective_nav2.yaml','-v',f'{HERE}:/workspace','-v',f'{HERE}/work/lane{LANE}:/workspace/work','isaac-go2-modecost:v17'],capture_output=True)
try:
    for _ in range(90):
        try:
            with socket.create_connection(('127.0.0.1',BRIDGE_PORT),timeout=.5):break
        except OSError:time.sleep(1)
    else:raise RuntimeError('Adapter did not start')
    print('BEGIN',name,flush=True)
    with (HERE/'work'/(name+'_launcher.log')).open('w',encoding='utf-8') as log:
        run([sys.executable,'-X','utf8','run_hidden.py','run_navigation.py','--mode',args.mode,'--mission',args.mission,
             '--scenario',args.scenario,'--seed',str(args.seed),'--output',str(folder)]+(['--hold-probe'] if args.label.startswith('hold') else []),cwd=HERE,stdout=log,stderr=subprocess.STDOUT)
    result=json.loads((folder/'result.json').read_text());assert not result.get('error'),result
    print('RESULT',json.dumps(result),flush=True)
finally:
    try:
        for file,label in [(f'lane{LANE}/nav2.log','nav2.log'),(f'run_navigation_{LANE}.log','simulator.log')]:
            if (HERE/'work'/file).exists():shutil.copy2(HERE/'work'/file,HERE/'work'/(name+'_'+label))
        with (HERE/'work'/(name+'_container.log')).open('w',encoding='utf-8') as log:
            subprocess.run([DOCKER,'logs',NAME],stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
        with (HERE/'work'/(name+'_live_controller.yaml')).open('w',encoding='utf-8') as log:
            try:subprocess.run([DOCKER,'exec',NAME,'bash','-lc','source /opt/ros/jazzy/setup.bash; ros2 param dump --no-daemon --spin-time 3 --timeout 8 /controller_server'],stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW,timeout=30)
            except subprocess.TimeoutExpired:log.write('PARAM_DUMP_TIMEOUT\n')
    finally:
        try:run([DOCKER,'stop','--time','3',NAME],capture_output=True)
        finally:run([DOCKER,'rm',NAME],capture_output=True)
