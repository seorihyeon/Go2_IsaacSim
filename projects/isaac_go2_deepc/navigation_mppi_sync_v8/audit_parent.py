"""Check the immutable previous experiment against its delivered hashes."""
from pathlib import Path
import hashlib,json,time
HERE=Path(__file__).resolve().parent;parent=HERE.parent/'navigation_mppi_diagnosis_v7'
manifest=json.loads((parent/'delivery_manifest.json').read_text());start=time.monotonic();size=0
for name,expected in manifest['files'].items():
    p=parent/name;assert p.stat().st_size==expected['bytes'],name
    digest=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(4*1024*1024),b''):digest.update(block)
    assert digest.hexdigest()==expected['sha256'],name;size+=p.stat().st_size
out=dict(status='unchanged',parent=str(parent),verified_files=len(manifest['files']),verified_bytes=size,
         manifest_sha256=hashlib.sha256((parent/'delivery_manifest.json').read_bytes()).hexdigest(),wall_s=time.monotonic()-start)
(HERE/'work'/'parent_preservation.json').write_text(json.dumps(out,indent=2),encoding='utf-8');print(json.dumps(out))
