from pathlib import Path
V=Path('../navigation_mixed_response_v13')
def adapt(f,repls,out=None):
    t=(V/f).read_text()
    for a,b in repls:
        assert a in t,a
        t=t.replace(a,b)
    Path(out or f).write_text(t)
Path('settings.py').write_text("""import os
LANE=int(os.environ.get('GO2_LANE','0'))
assert 0<=LANE<3
BRIDGE_PORT=8914+LANE
ROS_DOMAIN_ID=90+LANE
""")
adapt('run_hidden.py',[('from pathlib import Path','from pathlib import Path\nfrom settings import LANE'),("f'{target.stem}.log'","f'{target.stem}_{LANE}.log'")])
adapt('pipeline.py',[
    ('from settings import BRIDGE_PORT','from settings import LANE,BRIDGE_PORT'),("NAME='isaac-go2-mixed-v13'","NAME='isaac-go2-arx-v14-'+str(LANE)"),
    ('isaac-go2-mixed:v13','isaac-go2-arx:v14'),
    ('args=p.parse_args();check(args.label)',"""args=p.parse_args();check(args.label)
model=args.label.split('_')[-1]
assert model in ['arx','piece','poly','mlp'] and args.mode=='structured'
"""),
    ("'-e',f'ROS_DOMAIN_ID","'-e',f'GO2_ARX_MODEL={model}','-e',f'GO2_LANE={LANE}','-e',f'ROS_DOMAIN_ID"),
    ("'-v',f'{HERE}:/workspace',","'-v',f'{HERE}:/workspace','-v',f'{HERE}/work/lane{LANE}:/workspace/work',"),
    ("[('nav2.log','nav2.log'),('run_navigation.log','simulator.log')]","[(f'lane{LANE}/nav2.log','nav2.log'),(f'run_navigation_{LANE}.log','simulator.log')]"),
    ("result=json.loads((folder/'result.json').read_text())","result=json.loads((folder/'result.json').read_text())")])
adapt('verify_v13.py',[
    ('from response_numpy import rollout,load','from response_numpy import rollout,load,model as choose_model'),
    ("model=load(C_MODES[mode]['model_policy']);metrics=[]","family=name.split('_')[1];model=choose_model(family);metrics=[]"),
    ("key=int(read(path)['arrays']['sync'].ravel()[0]);","arrays=read(path)['arrays'];assert int(arrays['arx_model_id'].item())==['arx','poly','piece','mlp'].index(family);key=int(arrays['sync'].ravel()[0]);"),
    ('summary.update(mode=', 'summary.update(family=family,mode='),
    ('VERIFIED_V13','VERIFIED_V14')],'verify_v14.py')
for lane in range(3):Path('work/lane'+str(lane)).mkdir(exist_ok=True)
