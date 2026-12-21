"""Run full candidate reconstruction after native collection finishes."""
from pathlib import Path
import json
from analyze_optimizer import analyze
from select_command_rows import select
HERE=Path(__file__).resolve().parent
results=[]
for t in json.loads((HERE/'protocol.json').read_text())['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";p=HERE/'results'/name/'optimizer_analysis.json'
    if p.exists():value=json.loads(p.read_text())
    else:value=analyze(name)
    select(name)
    results.append({k:v for k,v in value.items() if k not in ['frames_data','command_matches','selected_branch']})
(HERE/'results/optimizer_audit_summary.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
print('ALL_OPTIMIZER_ARRAYS_AUDITED',sum(r['frames'] for r in results),flush=True)
