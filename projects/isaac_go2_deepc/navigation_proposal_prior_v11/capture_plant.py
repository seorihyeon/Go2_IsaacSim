"""Record external SDK spec evidence without touching the installation or assets."""
from pathlib import Path
import json,hashlib,shutil
R=Path(__file__).resolve().parent;source=Path(r'C:\isaacsim-6.2.0\exts\isaacsim.robot.policy.examples\isaacsim\robot\policy\examples\bundled\go2.py')
target=R/'evidence/sdk_go2_spec.py';shutil.copy2(source,target)
files=[p for p in (R/'results').glob('eval*/collision_geometry.json') if p.is_file()]+[p for p in (R/'results').glob('reg*/collision_geometry.json') if p.is_file()]
assert len(files)==21;hashes={str(p.relative_to(R)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
protocol=json.loads((R/'protocol.json').read_text());paired={}
for t in protocol['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";value=hashlib.sha256((R/'results'/name/'collision_geometry.json').read_bytes()).hexdigest();paired.setdefault(t['mission'],set()).add(value)
assert all(len(values)==1 for values in paired.values()),'Paired physical geometry differs'
report=dict(sdk_installation=r'C:\isaacsim-6.2.0',sdk_spec_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
    expected_physx_policy_sha256_from_sdk_spec='984c802b8acd68c3199605ff36603f91ac9f3192eb1ebcfd80b0e764831abe0f',
    expected_policy_hash_is_spec_evidence_not_independent_rehash_of_remote_model=True,
    usd_reference='https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.2/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd',
    collision_geometry_sha256=hashes,distinct_collision_geometry_files=len(set(hashes.values())),
    paired_geometry_hashes_by_mission={k:sorted(v) for k,v in paired.items()},paired_geometry_identical=True,
    scope='External SDK source/spec captured after evaluation; not a claim that the full C installation and remote asset tree are frozen; actual per-trial27-collider metadata and200Hz transforms are retained')
(R/'evidence/plant_environment.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print('PLANT_EVIDENCE_CAPTURED',len(files),report['distinct_collision_geometry_files'])
