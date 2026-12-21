"""Two separate physical traversability diagnostics after the frozen Nav2 study."""
from pathlib import Path
import subprocess,sys,json,hashlib,shutil
from analyze import analyze,read_rows
HERE=Path(__file__).resolve().parent
protocol=json.loads((HERE/'physical_gate_protocol.json').read_text(encoding='utf-8'))
results=[]
for repeat in [1,2]:
    for name,digest in protocol['frozen_files'].items():
        assert hashlib.sha256((HERE/name).read_bytes()).hexdigest()==digest,name
    assert hashlib.sha256((HERE/'run_gate_line.py').read_bytes()).hexdigest()==protocol['source_sha256']
    assert hashlib.sha256((HERE/'geometry_profiles.json').read_bytes()).hexdigest()==protocol['geometry_profiles_sha256']
    folder=HERE/'results'/f'physical{repeat}_measured_pulled_chairs'
    assert not folder.exists()
    snapshot=HERE/'results'/(folder.name+'_sources');snapshot.mkdir()
    for name in list(protocol['frozen_files'])+['physical_gate_protocol.json']:
        shutil.copy2(HERE/name,snapshot/name)
    subprocess.run([sys.executable,'-X','utf8',str(HERE/'run_hidden.py'),'run_gate_line.py',
                    '--scenario','pulled_chairs','--profile','measured','--mission','gate_aligned',
                    '--output',str(folder)],check=True,cwd=HERE,creationflags=subprocess.CREATE_NO_WINDOW)
    shutil.copy2(HERE/'work/run_gate_line.log',HERE/'work'/(folder.name+'_simulator.log'))
    result=json.loads((folder/'result.json').read_text());assert not result.get('error')
    assert result['navigation_backend']=='ground-truth line follower; NO Nav2'
    metrics=analyze(folder)
    rows=read_rows(folder/'trace.csv');physics=read_rows(folder/'physics_trace.csv')
    final_stop=all(r['state']=='line_stopping' for r in rows[-11:]) and metrics['stopped']
    safe=all(metrics[k]==0 for k in ['footprint_overlap_physics_samples','fallen_physics_samples','envelope_violation_physics_samples'])
    fully_out=len(physics)>=200 and all(r['collider_world_xmin']>3.65 for r in physics[-200:])
    metrics.pop('verdict')
    checks=dict(final_stop=final_stop,safe_geometry=safe,fully_out=fully_out,direct_gate=metrics['direct_gate_passed'])
    metrics.update(diagnostic_verdict='passed' if all(checks.values()) else 'not_verified',
                   verification_failure_reasons=[k for k,v in checks.items() if not v],
                   navigation_backend=result['navigation_backend'],full_body_out_during_final_stop=fully_out,
                   declared_navigation_status_not_used=True)
    results.append(metrics)
    (HERE/'results/physical_verification.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
    print('PHYSICAL_DIAGNOSTIC_VERIFIED',json.dumps(metrics),flush=True)
