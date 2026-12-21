"""Predeclare diagnostics and freeze runtime before final evaluation."""
from pathlib import Path
import hashlib,json
from configuration import parameters
HERE=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
trials=[]
for rep in [1,2]:
    for mission in ['reverse_near','reverse_goal']:
        for mode in (['existing','reverse','preference'] if rep==1 else ['preference','reverse','existing']):
            trials.append(dict(label='diag'+str(rep),mode=mode,scenario='baseline',mission=mission))
files=['configuration.py','control.py','controller_contract.json','pipeline.py','nav_server.py','nav_launch.py',
       'run_navigation.py','run_branch.py','run_hidden.py','python.cmd','settings.py','footprint.py','geometry_profiles.json',
       'robot_envelope.py','runtime_geometry.py','scanner.py','layout.py','missions.py','nav2.yaml','navigate.xml',
       'trace_sink.hpp','instrument.py','trace_io.py','analyze_optimizer.py','CMakeLists.txt','Dockerfile']
for subdir in ['critic','instrumented','upstream']:
    files += [p.relative_to(HERE).as_posix() for p in (HERE/subdir).rglob('*') if p.is_file()]
protocol=dict(date='2026-12-11',trials=trials,image='isaac-go2-trace:v7',image_id='sha256:4b046ff7b9d7b66101c2cefe5bba407414c03c36f3dd8416acc97f5322293068',
    frozen_source_sha256={n:sha(HERE/n) for n in files},effective_nav2_sha256={mode:hashlib.sha256(parameters(mode).encode()).hexdigest() for mode in ['existing','reverse','preference']},
    scope='Native Go2 provided policy only, identical v6 geometry/constraints, noiseless exact pose, no hardware/realtime claim',
    branch_selection='For each mode/mission, first repetition. First uniquely matched command row after1s |observed vx|<.015 and distance>.26 with weighted vx>-.12 and at least one valid strong rear candidate prefix. Pick maximum-weight candidate among eligible; no outcome-based selection.',
    candidate_selection='Executed offset1; 10 controls (1s). Bounds vx[-.15,.3],vy+/- .2,wz+/-.7,norm<=.3. Firstvx<=-.12,absfirstvy<=.05,absfirstwz<=.1; meanprefixvx<=-.10,allprefixabsvy<=.10,abswz<=.3. Fullhorizon validity separately counted. Last candidate control not propagated in model, excluded from replay prefix.',
    branches=['recorded actual closed-loop next10 applied controls','frozen final filtered mean next10 controls','highest-weight eligible original candidate next10 controls'],
    branch_duration_s=1.,stop_duration_s=2.,
    replay_acceptance='Same full19link pose history for prefix; last1s position max error<=1e-4m,quaternion components<=1e-3,last.1s linear-velocity difference<=.005m/s. If not matched, no causal claim.',
    branch_motion='Net initial-body backward displacement>.025m over1s considered detectable initial response; not4s steady calibration. Fixed bounds/obstacle overlap/fall and stoppingmax all reported.',
    pilot='One instrumented reverse_near pilot; used only to validate recording/reconstruction, excluded from12 final diagnostics')
(HERE/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n',encoding='utf-8')
parent=HERE.parent/'navigation_reverse_v6'
(HERE/'parent_manifest.json').write_text(json.dumps({p.relative_to(parent).as_posix():sha(p) for p in parent.rglob('*') if p.is_file() and '__pycache__' not in p.parts and 'mplconfig' not in p.parts},indent=2)+'\n',encoding='utf-8')
print('FROZEN',len(trials),len(files))
