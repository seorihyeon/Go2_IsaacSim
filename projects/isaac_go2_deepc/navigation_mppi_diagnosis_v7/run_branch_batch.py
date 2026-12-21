"""Fresh native process for each branch; no policy/physics state carryover."""
from pathlib import Path
import json,subprocess,sys
from verify_branch import verify
HERE=Path(__file__).resolve().parent
jobs=json.loads((HERE/'results/branch_jobs.json').read_text())['jobs']
for job in jobs:
    folder=HERE/'results'/('replay_'+job['name'])
    if (folder/'verification.json').exists():print('PRESERVED',folder.name,flush=True);continue
    assert not folder.exists(),folder
    command=[sys.executable,'-X','utf8','run_hidden.py','run_branch.py','--mode',job['mode'],'--scenario','baseline',
             '--mission',job['mission'],'--output',str(folder),'--branch-spec',str(HERE/job['spec'])]
    print('BRANCH_BEGIN',folder.name,flush=True)
    with (HERE/'work'/(folder.name+'.log')).open('w',encoding='utf-8') as log:
        subprocess.run(command,cwd=HERE,stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW,check=True)
    result=verify(folder.name)
    if not result['aligned']:raise RuntimeError('Native prefix did not reproduce; no further causal branches until audited')
    if result['actual_future_position_max_error_m'] is not None and result['actual_future_position_max_error_m']>1e-4:
        raise RuntimeError('Actual1s future did not reproduce; audit before further branches')
print('ALL_BRANCHES_VERIFIED',flush=True)
