"""Verify the actual frozen inputs and raw-data classifications, including failed trials."""
from pathlib import Path
import hashlib
import json
from layout import SCENARIOS

HERE=Path(__file__).resolve().parent
protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
results=json.loads((HERE/'results/final_verification.json').read_text(encoding='utf-8'))
assert len(results)==12
assert {(r['directory'],r['scenario']) for r in results}=={
    (f'final{i}_{s}',s) for i in [1,2] for s in SCENARIOS}
assert hashlib.sha256((HERE/'analyze.py').read_bytes()).hexdigest()==protocol['analysis_sha256']
manifest=[]
for i in [1,2]:
    for scenario in SCENARIOS:
        name=f'final{i}_{scenario}'
        source=HERE/'results'/(name+'_sources')
        for filename,digest in protocol['frozen_control_files'].items():
            assert hashlib.sha256((source/filename).read_bytes()).hexdigest()==digest,(name,filename)
        folder=HERE/'results'/name
        for filename in ['trace.csv','physics_trace.csv','scans.jsonl.gz','hit_paths.json','scene_geometry.json',
                         'result.json','sensor_audit.json','leg_visibility.json','scene.png','navigation.gif']:
            path=folder/filename
            assert path.is_file() and path.stat().st_size>0
            manifest.append(dict(path=str(path.relative_to(HERE)),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),bytes=path.stat().st_size))
        metric=next(m for m in results if m['directory']==name)
        assert metric['trace_sha256']==hashlib.sha256((folder/'physics_trace.csv').read_bytes()).hexdigest()
        if metric['verdict']=='arrived' and scenario=='slalom':
            a,b=metric['slalom_cross_y_m']
            assert a<-.1 and b>.1, 'Declared slalom arrival must traverse both physical gates'
        if metric['verdict']=='arrived' and scenario=='detour070':
            assert metric['gate_cross_y_m']>1., 'Alternative route must bypass central narrow opening'
(HERE/'artifact_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
print('FROZEN_INPUTS_AND_ARTIFACTS_VERIFIED',len(manifest))
