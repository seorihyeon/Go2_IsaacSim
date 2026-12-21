"""Final independent recheck of instantaneous-box diagnostics and matched prefix."""
from pathlib import Path
import json,hashlib,math,numpy as np
from verify_instant_gate import analyze
from analyze import read_rows
HERE=Path(__file__).resolve().parent
protocol=json.loads((HERE/'dynamic_gate_protocol.json').read_text())
saved=json.loads((HERE/'results/dynamic_verification.json').read_text())
assert len(saved)==2 and {m['directory'] for m in saved}=={f'dynamic{i}_measured_pulled_chairs' for i in [1,2]}
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
manifest=json.loads((HERE/'artifact_manifest.json').read_text())
reference=json.loads((HERE/'results/calibration/collision_geometry_analytic.json').read_text())
for m in saved:
    folder=HERE/'results'/m['directory'];snapshot=HERE/'results'/(folder.name+'_sources')
    for filename,digest in protocol['frozen_files'].items():assert sha(HERE/filename)==sha(snapshot/filename)==digest,(folder.name,filename)
    assert sha(HERE/'dynamic_gate_protocol.json')==sha(snapshot/'dynamic_gate_protocol.json')
    fresh=analyze(folder)
    assert all(m[k]==v for k,v in fresh.items())
    current=read_rows(folder/'trace.csv');physics=read_rows(folder/'physics_trace.csv')
    assert all(math.isfinite(v) for row in current+physics for v in row.values() if isinstance(v,float))
    baseline=read_rows(HERE/'results/physical1_measured_pulled_chairs/trace.csv')
    prefix=min(len(current),len(baseline))
    difference=max(abs(a[k]-b[k]) for a,b in zip(current[:prefix],baseline[:prefix]) for k in ['x','y','yaw','applied_vx','applied_wz'])
    assert difference==m['static_guard_prefix_max_pose_command_delta']<1e-5 and prefix==m['prefix_samples_compared']
    geometry=json.loads((folder/'collision_geometry.json').read_text())
    assert len(geometry['shapes'])==27 and geometry['link_paths']==reference['link_paths']
    for actual,expected in zip(geometry['shapes'],reference['shapes']):
        assert actual['path']==expected['path'] and np.allclose(actual['corners_link'],expected['corners_link'],atol=1e-6,rtol=0.)
    for name in ['trace.csv','physics_trace.csv','link_transforms.npz','collision_geometry.json','scans.jsonl.gz','hit_paths.json',
                 'scene_geometry.json','result.json','sensor_audit.json','scene.png','navigation.gif','scene_snapshot.usda']:
        p=folder/name;assert p.is_file() and p.stat().st_size>0
        manifest.append(dict(path=p.relative_to(HERE).as_posix(),bytes=p.stat().st_size,sha256=sha(p)))
    p=HERE/'results'/(folder.name+'_paths.json');assert p.is_file()
    manifest.append(dict(path=p.relative_to(HERE).as_posix(),bytes=p.stat().st_size,sha256=sha(p)))
    print('INSTANT_BODY_RAW_AUDIT',folder.name,m['diagnostic_verdict'],flush=True)
assert len(manifest)==len({p['path'] for p in manifest})
(HERE/'artifact_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
(HERE/'results/dynamic_release_audit.json').write_text(json.dumps(dict(trials=2,
    passed=sum(m['diagnostic_verdict']=='passed' for m in saved),
    independently_reconstructed=True,same_command_generator_prefix_checked=True,whole_body_exit_and_stop_checked=True,
    same_closed_loop_guard=False,privileged_diagnostic_only=True),indent=2)+'\n',encoding='utf-8')
print('TWO_INSTANT_BODY_DIAGNOSTICS_AUDITED')
