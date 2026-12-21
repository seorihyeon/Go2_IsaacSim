"""Real logged fields reject wrong softmax, offset and SG implementations."""
from pathlib import Path
import json
import trace_io as q
HERE=Path(__file__).resolve().parent
q.hand_checks()
files=sorted((HERE/'results/pilot_trace_reverse_reverse_near_baseline_optimizer').glob('*.gz'))
frame=max((q.read(p) for p in files[:20]),key=lambda f:abs(q.seq(f['arrays'],'filtered')[1,0]-q.seq(f['arrays'],'filtered')[0,0]))
q.verify(frame)
out=[]
original=q.softmax
def wrong_sign(cost,temp):
    v=q.np.exp((cost-cost.max())/temp);return v/v.sum()
q.softmax=wrong_sign
try:q.verify(frame);raise RuntimeError('Wrong softmax survived')
except AssertionError:out.append('wrong_cost_sign_rejected')
q.softmax=original
original_sg=q.sg;q.sg=lambda sequence,history:sequence.copy()
try:q.verify(frame);raise RuntimeError('Missing SG survived')
except AssertionError:out.append('missing_filter_rejected')
q.sg=original_sg
copy=dict(frame,arrays=dict(frame['arrays']))
copy['arrays']['returned_command']=q.seq(frame['arrays'],'filtered')[0].reshape(1,3)
try:q.verify(copy);raise RuntimeError('Wrong caller offset survived')
except AssertionError:out.append('wrong_execution_offset_rejected')
(HERE/'work/diagnostic_mutations.json').write_text(json.dumps(out,indent=2)+'\n',encoding='utf-8')
print(out)
