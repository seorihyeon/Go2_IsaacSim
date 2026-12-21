"""Two prespecified diagnostics; same commands, instantaneous full-body guard."""
from pathlib import Path
import subprocess,sys,json,hashlib,shutil
from verify_instant_gate import analyze
from analyze import read_rows
HERE=Path(__file__).resolve().parent
protocol=json.loads((HERE/'dynamic_gate_protocol.json').read_text())
results=[]
for repeat in [1,2]:
    for name,digest in protocol['frozen_files'].items():assert hashlib.sha256((HERE/name).read_bytes()).hexdigest()==digest,name
    folder=HERE/'results'/f'dynamic{repeat}_measured_pulled_chairs';assert not folder.exists()
    snapshot=HERE/'results'/(folder.name+'_sources');snapshot.mkdir()
    for name in list(protocol['frozen_files'])+['dynamic_gate_protocol.json']:shutil.copy2(HERE/name,snapshot/name)
    subprocess.run([sys.executable,'-X','utf8',str(HERE/'run_hidden.py'),'run_gate_line_dynamic.py','--scenario','pulled_chairs',
                    '--profile','measured','--mission','gate_aligned','--output',str(folder)],cwd=HERE,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    shutil.copy2(HERE/'work/run_gate_line_dynamic.log',HERE/'work'/(folder.name+'_simulator.log'))
    m=analyze(folder)
    original=read_rows(HERE/'results/physical1_measured_pulled_chairs/trace.csv');current=read_rows(folder/'trace.csv')
    prefix=min(len(original),len(current));error=max(abs(a[k]-b[k]) for a,b in zip(original[:prefix],current[:prefix]) for k in ['x','y','yaw','applied_vx','applied_wz'])
    m['static_guard_prefix_max_pose_command_delta']=error;m['prefix_samples_compared']=prefix
    assert error<1e-5,'Only guard changed; common-prefix commands and physics must match'
    results.append(m);(HERE/'results/dynamic_verification.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
    print('DYNAMIC_GEOMETRY_DIAGNOSTIC',json.dumps(m),flush=True)
