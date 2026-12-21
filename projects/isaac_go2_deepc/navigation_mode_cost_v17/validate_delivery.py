"""Cross-check reported times and counts against the raw recorded frames. Hash results for later verification."""
from pathlib import Path
import csv,json,statistics,hashlib,math
from freeze import check
R=Path(__file__).resolve().parent
D=R/'results'
def rows(f):
    with f.open(encoding='utf-8-sig') as s:return list(csv.DictReader(s))
def load(f):return json.loads(f.read_text(encoding='utf-8-sig'))
def validate():
    check('final')
    q=rows(D/'trials.csv');t=rows(D/'paired_time.csv')
    out={}
    assert len(q)==36 and len({r['name'] for r in q})==36
    for n in ['piece','mlp','imm','branch']:
        tests=[r for r in q if r['model']==n];p=[x for x in t if x['model']==n and x['warmup']=='False']
        assert len(p)==60
        all_times=[float(x['ms']) for x in p]
        snap=load(D/'paired_time.json')['summary'][n]
        assert math.isclose(statistics.median(all_times),snap['median']) and math.isclose(statistics.quantiles(all_times,n=100,method='inclusive')[94],snap['p95'])
        raw=[];success=0;strict=0;why=[]
        for r in tests:
            f=D/r['name'];audit=load(f/'selection_audit.json')
            a=audit['summary'];frames=audit['frames'];c=[v['compute_ms'] for v in frames]
            times=[v['t'] for v in frames]
            assert all(x<y for x,y in zip(times,times[1:])) and len(times)==len(set(times))
            assert len(c)==int(r['frames']) and all(x>0 and math.isfinite(x) for x in c)
            assert math.isclose(statistics.median(c),float(r['median_ms']))
            assert math.isclose(statistics.quantiles(c,n=100,method='inclusive')[94],float(r['p95_ms']))
            assert len([x for x in c if x>100])==int(r['over100'])
            raw+=c
            assert all(v['input_valid']==2000 for v in frames)
            assert all(v['guard_disagreement']==False for v in frames) or a['guard_model_disagreement_frames']>0
            if a['verdict']=='navigation_aborted':
                log=(R/'work'/(r['name']+'_nav2.log')).read_text(encoding='utf8',errors='replace')
                why.append(dict(trial=r['name'],progress_failure='Failed to make progress' in log))
            success+=int(r['operational_success']=='True')
            strict+=int(r['operational_success']=='True' and float(r['final_m'])<=.25)
        z=load(D/'summary.json')[n]['all']
        assert len(tests)==9 and z['strict25']==strict and z['operational_success']==success
        assert len(raw)==z['frames'] and sum(x>100 for x in raw)==z['over100']
        out[n]=dict(single_n=len(all_times),frames=len(raw),strict=strict,stop=success,aborts=why,median_per_run=z['core']['med'],over100=z['over100'])
    print(out);(R/'evidence/final_checks.json').write_text(json.dumps(out,indent=2))
def manifest():
    hashes={}
    for f in R.rglob('*'):
        if not f.is_file() or '__pycache__' in f.parts or f.name=='delivery_manifest.json':continue
        digest=hashlib.sha256()
        with f.open('rb') as source:
            while buf:=source.read(1048576):digest.update(buf)
        hashes[f.relative_to(R).as_posix()]=digest.hexdigest()
    (R/'delivery_manifest.json').write_text(json.dumps(hashes,indent=1))
    print('sha256',len(hashes))
if __name__=='__main__':
    import sys
    validate()
    if '--manifest' in sys.argv:manifest()
