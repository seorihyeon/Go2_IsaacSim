import copy,json
from pathlib import Path
from stall_metrics import blocks
R=Path(__file__).resolve().parent
rows=[dict(t=i/10,goal_distance=1-.005*i/10,sync_kind='fresh',sync_status=0,applied_vx=-.1,applied_vy=0,vx=-.005,vy=0) for i in range(21)]
rows[10]['sync_status']=4;rows[11]['applied_vx']=0
b,longest=blocks(rows,0);assert b[0]['active'] and b[0]['translation_stall'] and not b[1]['active'] and not b[1]['translation_stall'] and longest==1
# Current ACK at t1.0 is a stop, but it did not cause the just-ended interval.
assert abs(b[0]['goal_distance_gain_m']-.005)<1e-12 and b[0]['mean_body_speed_m_s']==.005
edge=copy.deepcopy(rows[:11]);edge[10]['sync_status']=0
for r in edge:r['vx']=-.01;r['goal_distance']=1-.01*r['t']
bb,_=blocks(edge,0);assert bb[0]['progress_stall'] and not bb[0]['translation_stall'] and bb[0]['mean_body_speed_m_s']==.01
for i,r in enumerate(edge):r['vx']=-.005;r['goal_distance']=1-.005*r['t'];r['applied_vx']=-.03 if i<=8 else 0
bb,_=blocks(edge,0);assert bb[0]['command_active_fraction']==.8 and bb[0]['translation_stall']
edge[8]['applied_vx']=0;bb,_=blocks(edge,0);assert bb[0]['command_active_fraction']==.7 and not bb[0]['translation_stall']
assert blocks(rows[:10],0)==([],0)
(R/'evidence/stall_boundary_checks.json').write_text(json.dumps(dict(passed=True,cases=['previous-source ACK alignment','physical gain .005m over1s','speed equality .01 excluded','commandnorm .03 and80percent included','70percent excluded','incomplete window excluded']),indent=2),encoding='utf-8');print('STALL_SOURCE_ACK_AND_BOUNDARIES_PASS')
