"""Seal static delivered files; exclude this command's still-open stdout log."""
from pathlib import Path
import hashlib,json
R=Path(__file__).resolve().parent;excluded={'delivery_manifest.json','work/seal_delivery.log'}
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(8*1024*1024),b''):h.update(block)
    return h.hexdigest()
files={}
for p in sorted(R.rglob('*')):
    if not p.is_file() or '__pycache__' in p.parts:continue
    name=p.relative_to(R).as_posix()
    if name in excluded:continue
    files[name]=dict(bytes=p.stat().st_size,sha256=sha(p))
manifest=dict(status='complete',date='2026-12-12',file_count=len(files),total_bytes=sum(v['bytes'] for v in files.values()),excluded_active_log='work/seal_delivery.log',files=files)
(R/'delivery_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
# Verify the actual serialized artifact and every listed file after writing it.
saved=json.loads((R/'delivery_manifest.json').read_text());assert len(saved['files'])==saved['file_count']
for name,rec in saved['files'].items():
    p=R/name;assert p.stat().st_size==rec['bytes'] and sha(p)==rec['sha256'],name
print('DELIVERY_SEAL_VERIFIED',saved['file_count'],saved['total_bytes'],flush=True)
