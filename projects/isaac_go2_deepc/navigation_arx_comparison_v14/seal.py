from models import R,V,sha,json
from freeze import check
from pathlib import Path
check('delivered')
p=json.loads((R/'protocol.json').read_text())
assert len(p['trials'])==36
assert all((R/'results'/t['name']/fn).is_file() for t in p['trials'] for fn in ('selection_audit.json','result.json','physics_trace.csv','navigation.gif'))
assert all((R/s).exists() for s in ['report.html','README_ko.txt','evidence/paths.png','results/paired_time.csv','evidence/runtime.json'])
assert all(sha(V/path)==h for path,h in json.loads((V/'protocol.json').read_text())['frozen_source_sha256'].items())
assert sha(V/'response_model.json')==sha(R/'response_model.json')
assert sha(V/'controller_contract.json')==sha(R/'controller_contract.json')
assert sha(V/'configuration.py')==sha(R/'configuration.py')
paths=sorted(f for f in R.rglob('*') if f.is_file() and '__pycache__' not in f.parts and f.name!='delivery_manifest.json')
files={p.relative_to(R).as_posix():sha(p) for p in paths}
data={'count':len(files),'bytes':sum(p.stat().st_size for p in paths),'v13_code_and_model_check':True,'files':files}
path=R/'delivery_manifest.json'
path.write_text(json.dumps(data,indent=1),encoding='utf8')
assert all(sha(R/k)==h for k,h in json.loads(path.read_text())['files'].items())
print('SEALED',len(files),data['bytes'])
