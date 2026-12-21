"""Recheck the separate line-specific verdict and its frozen physical evidence."""
from pathlib import Path
import hashlib,json
import numpy as np
from analyze import analyze,read_rows
HERE=Path(__file__).resolve().parent
protocol=json.loads((HERE/'physical_gate_protocol.json').read_text())
saved=json.loads((HERE/'results/physical_verification.json').read_text())
assert len(saved)==2 and {m['directory'] for m in saved}=={f'physical{i}_measured_pulled_chairs' for i in [1,2]}
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
manifest=json.loads((HERE/'artifact_manifest.json').read_text())
for m in saved:
    folder=HERE/'results'/m['directory'];snapshot=HERE/'results'/(m['directory']+'_sources')
    for filename,digest in protocol['frozen_files'].items():
        assert sha(HERE/filename)==sha(snapshot/filename)==digest,(folder.name,filename)
    assert sha(HERE/'physical_gate_protocol.json')==sha(snapshot/'physical_gate_protocol.json')
    rows=read_rows(folder/'trace.csv');physics=read_rows(folder/'physics_trace.csv')
    assert {r['state'] for r in rows}<={'idle','line_tracking','line_stopping'},'No fabricated Nav2 success state'
    assert all(abs(r['command_vx'])<=.120001 and abs(r['command_wz'])<=.350001 for r in rows)
    fresh=analyze(folder)
    for key,value in fresh.items():
        if key!='verdict':assert m[key]==value,(folder.name,key)
    checks=dict(final_stop=fresh['stopped'] and all(r['state']=='line_stopping' for r in rows[-11:]),
                safe_geometry=all(fresh[k]==0 for k in ['footprint_overlap_physics_samples','fallen_physics_samples','envelope_violation_physics_samples']),
                fully_out=len(physics)>=200 and min(r['collider_world_xmin'] for r in physics[-200:])>3.65,
                direct_gate=fresh['direct_gate_passed'])
    assert m['diagnostic_verdict']==('passed' if all(checks.values()) else 'not_verified')
    assert m['verification_failure_reasons']==[k for k,v in checks.items() if not v]
    assert m['full_body_out_during_final_stop']==checks['fully_out']
    reference=json.loads((HERE/'results/calibration/collision_geometry_analytic.json').read_text())
    actual=json.loads((folder/'collision_geometry.json').read_text())
    assert len(actual['shapes'])==len(reference['shapes'])==27
    for a,b in zip(actual['shapes'],reference['shapes']):
        assert a['path']==b['path'] and np.allclose(a['corners_link'],b['corners_link'],atol=1e-6,rtol=0.)
    for name in ['trace.csv','physics_trace.csv','link_transforms.npz','collision_geometry.json','scans.jsonl.gz',
                 'hit_paths.json','scene_geometry.json','result.json','sensor_audit.json','leg_visibility.json',
                 'scene.png','navigation.gif','scene_snapshot.usda']:
        p=folder/name;assert p.is_file() and p.stat().st_size>0
        manifest.append(dict(path=p.relative_to(HERE).as_posix(),bytes=p.stat().st_size,sha256=sha(p)))
    p=HERE/'results'/(folder.name+'_paths.json');assert p.is_file()
    manifest.append(dict(path=p.relative_to(HERE).as_posix(),bytes=p.stat().st_size,sha256=sha(p)))
    print('PHYSICAL_RAW_AUDIT',folder.name,m['diagnostic_verdict'],flush=True)
assert len({p['path'] for p in manifest})==len(manifest)
(HERE/'artifact_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
(HERE/'results/physical_release_audit.json').write_text(json.dumps(dict(trials=2,
    passed=sum(m['diagnostic_verdict']=='passed' for m in saved),
    line_specific_raw_verdict_checked=True,no_nav2_success_fabricated=True,frozen_sources_verified=True),indent=2)+'\n',encoding='utf-8')
print('TWO_SEPARATE_PHYSICAL_DIAGNOSTICS_AUDITED')
