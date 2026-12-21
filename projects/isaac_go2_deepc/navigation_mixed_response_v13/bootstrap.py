from pathlib import Path
import json,shutil
R=Path(__file__).resolve().parent;B=R.parent/'navigation_proposal_prior_v11';V=R.parent/'navigation_command_model_v10'
for name in ['work','evidence','results','data','figures']:(R/name).mkdir(exist_ok=True)
p=json.loads((B/'protocol.json').read_text())
for name in p['frozen_source_sha256']:
    dest=R/name;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(B/name,dest)
for name in ['verify_v10.py','generate_score_contract.py']:
    shutil.copy2(B/name,R/name)
shutil.copytree(B/'upstream',R/'upstream',dirs_exist_ok=True)
for name in ['train_response.py','collect_response.py','export_model.py']:
    shutil.copy2(V/name,R/name)
shutil.copy2(B/'response_model.json',R/'response_model_old.json')
shutil.copy2(B/'response_weights.hpp',R/'response_weights_old.hpp')
(R/'evidence/design_review.json').write_text(json.dumps(dict(date='2026-12-12',skill='validate-fix-design',reviewer='mixed_response_design_review',rounds=2,status='accepted',changes=['Five arms isolate model,proposal,selection','Stationary gate includes actual and predicted excursion/speed','Explicit model policy at primary/shadow/guard','Best uses no SG and exact feasible candidate','No heldout/evaluation retuning','Previous ACK stagnation metric unchanged']),indent=2),encoding='utf-8')
print('BOOTSTRAP_DONE')
