"""Audit all frozen profile/mission inputs and independently recompute16 native runs."""
from pathlib import Path
from collections import Counter
import hashlib,json
import numpy as np
from analyze import analyze,check_geometry
from footprint import configuration,safety_bounds,nav_parameters
from missions import goals,start
from layout import SCENARIOS,BOUNDS,HEIGHTS,HEIGHT_BAND,build_layout
HERE=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
correction=json.loads((HERE/'observer_correction.json').read_text(encoding='utf-8'))
for filename,digest in correction['evidence_files'].items():assert sha(HERE/filename)==digest,filename
assert sha(HERE/correction['original_source'])==correction['historical_files']['robot_envelope.py']
saved=json.loads((HERE/'results/final_verification.json').read_text(encoding='utf-8'))
assert len(saved)==16
assert Counter((m['profile'],m['mission']) for m in saved)==Counter({('legacy','room'):6,('measured','room'):6,('legacy','gate_aligned'):2,('measured','gate_aligned'):2})
assert {(m['profile'],m['scenario']) for m in saved if m['mission']=='room'}=={(p,s) for p in ['legacy','measured'] for s in SCENARIOS}
check_geometry();manifest=[]
assert sha(HERE/'photo_reference.png')==protocol['reference_photo_sha256']
expected={f"{t['label']}_{t['profile']}_{t['scenario']}" for t in protocol['trials']}
assert {m['directory'] for m in saved}==expected
for task in protocol['trials']:
    name=f"{task['label']}_{task['profile']}_{task['scenario']}";folder=HERE/'results'/name
    snapshot=HERE/'results'/(name+'_sources')
    for filename,digest in protocol['frozen_control_files'].items():
        assert sha(snapshot/filename)==digest,(name,filename)
        assert sha(HERE/filename)==correction['corrected_files'].get(filename,digest),(name,filename,'current')
    assert (snapshot/'effective_nav2.yaml').read_text(encoding='utf-8')==nav_parameters(task['profile'])
    scene=json.loads((folder/'scene_geometry.json').read_text(encoding='utf-8'))
    assert scene['components']==build_layout(task['scenario'])
    assert scene['bounds']==BOUNDS and scene['sensor_heights']==HEIGHTS and scene['projection_height_band']==HEIGHT_BAND
    assert scene['planning_bounds']==configuration(task['profile'])['bounds'] and scene['planning_padding_m']==configuration(task['profile'])['padding_m']
    assert scene['safety_bounds']==safety_bounds() and scene['live_geometry_logged'] is True
    assert scene['mission']==task['mission'] and scene['mission_goals']==goals(task['mission'])
    assert scene['start']==start(task['mission']) and scene['goal']==goals(task['mission'])[-1]
    calibration=json.loads((HERE/'results/calibration/collision_geometry.json').read_text())
    actual_geometry=json.loads((folder/'collision_geometry.json').read_text())
    assert actual_geometry['link_paths']==calibration['link_paths']
    assert len(actual_geometry['shapes'])==len(calibration['shapes'])==27
    for actual,reference in zip(actual_geometry['shapes'],calibration['shapes']):
        assert actual['path']==reference['path'] and actual['primitive_type']==reference['primitive_type']
        assert np.allclose(actual['corners_link'],reference['corners_link'],atol=1e-6,rtol=0.)
    fresh=analyze(folder);assert fresh==next(m for m in saved if m['directory']==name)
    for filename in ['trace.csv','physics_trace.csv','link_transforms.npz','collision_geometry.json','scans.jsonl.gz','hit_paths.json','scene_geometry.json','result.json','sensor_audit.json','leg_visibility.json','scene.png','navigation.gif','scene_snapshot.usda']:
        p=folder/filename;assert p.is_file() and p.stat().st_size>0
        manifest.append(dict(path=p.relative_to(HERE).as_posix(),bytes=p.stat().st_size,sha256=sha(p)))
    p=HERE/'results'/(name+'_paths.json');plans=json.loads(p.read_text(encoding='utf-8'))
    assert isinstance(plans,list) and all(isinstance(p.get('points'),list) for p in plans)
    if fresh['verdict']=='arrived':assert any(p['points'] for p in plans)
    manifest.append(dict(path=p.relative_to(HERE).as_posix(),bytes=p.stat().st_size,sha256=sha(p)))
    sensor=json.loads((folder/'sensor_audit.json').read_text())
    assert len(sensor['cases'])==2 and all(c['max_native_ray_error_m']<.002 for c in sensor['cases'])
    print('RAW_AUDIT',name,fresh['verdict'],flush=True)
parent=json.loads((HERE/'parent_manifest.json').read_text())
for filename,digest in parent.items():assert sha(HERE.parent/'navigation_photo_v3'/filename)==digest,('Parent modified',filename)
for filename,digest in protocol['calibration_files'].items():assert sha(HERE/filename)==digest,filename
primitive=json.loads((HERE/'results/primitive_extent_audit.json').read_text())
assert len(primitive)==17 and all(r['primitive_envelope_violation_samples']==0 for r in primitive)
assert {r['directory'] for r in primitive}==expected|{'calibration'}
assert all(r['direct_gate_passed']==r['previous_direct_gate_passed'] for r in primitive[1:])
assert all(r['direct_gate_passed']==next(m['direct_gate_passed'] for m in saved if m['directory']==r['directory']) for r in primitive[1:])
(HERE/'artifact_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
(HERE/'results/release_audit.json').write_text(json.dumps(dict(trials=16,verdict_counts=dict(Counter(m['verdict'] for m in saved)),frozen_inputs_verified=True,physical_robot_unchanged=True,parent_sources_unchanged=True,all_live_collider_frames_independently_reconstructed=True,artifacts=len(manifest)),indent=2)+'\n',encoding='utf-8')
print('SIXTEEN_NATIVE_TRIALS_AND_FROZEN_GEOMETRY_VERIFIED',len(manifest))
