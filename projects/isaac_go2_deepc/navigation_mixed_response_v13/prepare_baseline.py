from pathlib import Path
import shutil,json
R=Path(__file__).resolve().parent;B=R.parent/'navigation_proposal_prior_v11';T=R/'evidence/baseline_native_v11';T.mkdir()
for name in json.loads((B/'protocol.json').read_text())['frozen_source_sha256']:
    f=T/name;f.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(B/name,f)
shutil.copytree(B/'upstream',T/'upstream');(T/'results').mkdir();(T/'work').mkdir()
print('ISOLATED_OLD_RUNTIME_READY',T)
