"""Audit six final trials against frozen inputs and recomputed raw evidence."""
from pathlib import Path
from collections import Counter
import hashlib
import json
from analyze import analyze, check_geometry
from layout import SCENARIOS, BOUNDS, START, GOAL, HEIGHTS, HEIGHT_BAND, build_layout

HERE=Path(__file__).resolve().parent
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
assert sha(HERE/'analyze.py')==protocol['analysis_sha256']
assert sha(HERE/'photo_reference.png')==protocol['reference_photo_sha256']
assert protocol['bounds']==BOUNDS and protocol['start']==START and protocol['goal']==GOAL
check_geometry()
saved=json.loads((HERE/'results/final_verification.json').read_text(encoding='utf-8'))
assert len(saved)==6
expected={f'final{i}_{s}' for i in [1,2] for s in SCENARIOS}
assert {m['directory'] for m in saved}==expected
diagnosis=json.loads((HERE/'results/outcome_diagnosis.json').read_text(encoding='utf-8'))
assert len(diagnosis)==6 and {d['directory'] for d in diagnosis}==expected
assert all(d['verdict']==next(m['verdict'] for m in saved if m['directory']==d['directory']) for d in diagnosis)
manifest=[];verified=[]
for repeat in [1,2]:
    for scenario in SCENARIOS:
        name=f'final{repeat}_{scenario}';folder=HERE/'results'/name
        source=HERE/'results'/(name+'_sources')
        for filename,digest in protocol['frozen_control_files'].items():
            assert sha(HERE/filename)==sha(source/filename)==digest,(name,filename)
        assert sha(source/'analyze.py')==protocol['analysis_sha256']
        scene=json.loads((folder/'scene_geometry.json').read_text(encoding='utf-8'))
        assert scene['components']==build_layout(scenario)
        assert scene['bounds']==BOUNDS and scene['goal']==GOAL and scene['start']==START
        assert scene['sensor_heights']==HEIGHTS and scene['projection_height_band']==HEIGHT_BAND
        metric=analyze(folder)
        assert metric==next(m for m in saved if m['directory']==name),'Raw recomputation changed'
        # Baseline's development trajectory actually used the central aisle. Do not
        # prescribe a route to the other cases or turn an aborted run into a detour.
        if scenario=='blocked_main' and metric['verdict']=='arrived':
            assert metric['route_kind']=='outer_aisle','Claimed detour must cross the outer gate'
        verified.append(metric)
        for filename in ['trace.csv','physics_trace.csv','scans.jsonl.gz','hit_paths.json',
                         'scene_geometry.json','result.json','sensor_audit.json','leg_visibility.json',
                         'scene.png','navigation.gif','scene_snapshot.usda']:
            path=folder/filename;assert path.is_file() and path.stat().st_size>0
            manifest.append(dict(path=path.relative_to(HERE).as_posix(),sha256=sha(path),bytes=path.stat().st_size))
        path=HERE/'results'/(name+'_paths.json')
        plans=json.loads(path.read_text(encoding='utf-8'))
        assert isinstance(plans,list) and all(isinstance(p.get('points'),list) for p in plans)
        if metric['verdict']=='arrived':assert any(p['points'] for p in plans)
        manifest.append(dict(path=path.relative_to(HERE).as_posix(),sha256=sha(path),bytes=path.stat().st_size))
        audit=json.loads((folder/'sensor_audit.json').read_text(encoding='utf-8'))
        assert len(audit['cases'])==2
        assert all(c['max_native_ray_error_m']<.002 for c in audit['cases'])
parent=json.loads((HERE/'parent_manifest.json').read_text(encoding='utf-8'))
# Parent snapshots are hashes of copied files; check their originals are untouched.
for filename,digest in parent.items():
    assert sha(HERE.parent/'navigation_office_v2'/filename)==digest,('Parent changed',filename)
(HERE/'artifact_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
(HERE/'results/release_audit.json').write_text(json.dumps(dict(
    trials=len(verified),verdict_counts=dict(Counter(m['verdict'] for m in verified)),
    frozen_inputs_verified=True,independent_raw_recomputation=True,
    all_scene_components_match_canonical_layout=True,
    parent_sources_unchanged=True,
    sensor_geometry_audit_passed=True,artifacts=len(manifest)),indent=2)+'\n',encoding='utf-8')
print('SIX_NATIVE_TRIALS_RAW_AND_FROZEN_INPUTS_VERIFIED',len(manifest))
