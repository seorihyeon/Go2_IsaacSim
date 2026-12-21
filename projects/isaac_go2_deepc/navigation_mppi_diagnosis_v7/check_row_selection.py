"""Hand fixture: twelve uses of one command must select first eligible t=1.0."""
from pathlib import Path
import csv,json
import select_command_rows as selector
HERE=Path(__file__).resolve().parent
root=HERE/'work/row_selection_fixture';folder=root/'results/toy';folder.mkdir(parents=True,exist_ok=True)
frame=dict(cycle_id=1,returned=[-.1,0.,0.],command_event_sequence=1,weighted=[-.1,0.,0.],selected_candidate=0,stamp_s=0.)
analysis=dict(frames_data=[frame],command_matches=[dict(sequence=1,matching_cycles=[1])],selected_branch=dict(applied_row=dict(t=1.2)))
(folder/'optimizer_analysis.json').write_text(json.dumps(analysis),encoding='utf-8')
rows=[dict(command_sequence=1,state='active',t=(i+1)/10,vx=0.,goal_distance=.4,
           raw_vx=-.1,raw_vy=0.,raw_wz=0.,command_vx=-.1,command_vy=0.,command_wz=0.) for i in range(12)]
with (folder/'trace.csv').open('w',newline='') as f:
    writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
selector.HERE=root;value=selector.select('toy')
assert len(value['observed_rows'])==12 and value['selected_branch']['applied_row']['t']==1.0
source=(HERE/'select_command_rows.py').read_text(encoding='utf-8')
old="first=min(eligible,key=lambda r:r['t'])";assert source.count(old)==1
space={'__file__':str(HERE/'select_command_rows.py'),'__name__':'wrong_last_row'}
exec(compile(source.replace(old,"first=max(eligible,key=lambda r:r['t'])"),'wrong_last_row','exec'),space);space['HERE']=root
bad=space['select']('toy');assert bad['selected_branch']['applied_row']['t']==1.2
try:assert bad['selected_branch']['applied_row']['t']==1.0;raise RuntimeError('Wrong last-row mutation survived')
except AssertionError:pass
(HERE/'work/row_selection_check.json').write_text(json.dumps(dict(status='passed',expected_first=1.0,wrong_mutation=1.2,wrong_mutation_rejected=True)),encoding='utf-8')
print('FIRST_ELIGIBLE_ROW_HAND_CHECK_AND_WRONG_LAST_MUTATION_PASS')
