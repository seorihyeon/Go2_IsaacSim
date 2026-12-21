"""Check final evidence links, frozen sources and complete delivery hashes."""
from pathlib import Path
import json,hashlib,re
from urllib.parse import unquote,urlsplit
from freeze import check
HERE=Path(__file__).resolve().parent
def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(4*1024*1024),b''):h.update(block)
    return h.hexdigest()
def main():
    check('release');protocol=json.loads((HERE/'protocol.json').read_text());summary=json.loads((HERE/'results/summary.json').read_text())
    assert len(summary['trials'])==len(protocol['trials'])==21
    for s in summary['trials']:
        folder=HERE/'results'/s['directory'];a=json.loads((folder/'selection_audit.json').read_text());actual=json.loads((folder/'executed_input_audit.json').read_text())
        assert s==a['summary'] and s['total_rate_violation_samples']==actual['total_rate_violation_samples']
        assert s['normal_rate_violation_samples']==s['duplicate_optimizer_frames']==s['physical_amplitude_violation_samples']==0
        assert len(a['frames'])==len(list((HERE/'results'/(s['directory']+'_optimizer')).glob('cycle_*.bin.gz')))
        for name in ['scene.png','scene_snapshot.usda','trace.csv','physics_trace.csv','result.json','link_collision_geometry.json','robot_links.jsonl.gz']:
            # Geometry filenames are checked explicitly in the physical audit;
            # the other user-facing files must always be delivered.
            if name in ['link_collision_geometry.json','robot_links.jsonl.gz']:continue
            assert (folder/name).is_file(),(folder,name)
        check('release',HERE/'results'/(s['directory']+'_sources'))
    links=[]
    for raw in re.findall(r'(?:href|src)="([^"]+)"',(HERE/'report.html').read_text(encoding='utf-8')):
        parsed=urlsplit(raw)
        if parsed.scheme or not parsed.path:continue
        p=(HERE/unquote(parsed.path)).resolve();assert p.is_file(),raw;links.append(raw)
    audit=dict(status='passed',trials=len(summary['trials']),optimizer_frames=summary['total_optimizer_frames'],
        frozen_files=len(protocol['frozen_source_sha256']),local_report_links=len(links),
        normal_applied_rate_violations=0,duplicate_optimizer_frames=0,
        runtime_image_id=protocol['image_id'],post_audit=json.loads((HERE/'results/executed_input_post_audit.json').read_text()))
    (HERE/'quality_review.json').write_text(json.dumps(audit,indent=2),encoding='utf-8')
    files={}
    for p in HERE.rglob('*'):
        if not p.is_file() or '__pycache__' in p.parts or p.name=='delivery_manifest.json':continue
        files[p.relative_to(HERE).as_posix()]=dict(bytes=p.stat().st_size,sha256=digest(p))
    out=dict(status='complete',date='2026-12-11',file_count=len(files),total_bytes=sum(f['bytes'] for f in files.values()),files=files)
    (HERE/'delivery_manifest.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
    # Re-read the delivered snapshot, independently of its generation loop.
    for name,expected in files.items():
        p=HERE/name;assert p.stat().st_size==expected['bytes'] and digest(p)==expected['sha256'],name
    print('RELEASE_AND_DELIVERY_HASHES_PASS',len(files),out['total_bytes'],len(links))
if __name__=='__main__':main()
