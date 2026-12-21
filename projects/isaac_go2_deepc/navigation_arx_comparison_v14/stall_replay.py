"""Post hoc contrast: same historical observations, same applied commands during contiguous body stalls."""
from models import *
from response_numpy import model
from analyze import read_rows
from stall_metrics import blocks
from aggregate import write_csv
records=[]
for t in json.loads((R/'protocol.json').read_text())['trials']:
    folder=R/'results'/t['name']
    if not (folder/'selection_audit.json').exists():continue
    rows=read_rows(folder/'trace.csv');gt=json.loads((folder/'result.json').read_text())['goal_time']
    b,_=blocks(rows,gt);run=0
    for j,item in enumerate(b):
        run=run+1 if item['translation_stall'] else 0
        if run%3 or not run:continue
        k=round(10*(gt+b[j-2]['start_s']))-1
        hh=np.array([[r[a] for a in ['vx','vy','wz','roll','pitch','height','applied_vx','applied_vy','applied_wz']] for r in rows[k-5:k+1]])
        cmd=np.array([[r['applied_'+a] for a in ['vx','vy','wz']] for r in rows[k+1:k+31]])
        pos=np.array([[r[a] for a in ['x','y','yaw']] for r in rows[k:k+31]])
        q=dict(trial=t['name'],t_s=rows[k]['t'],vx=cmd[:,0].mean(),vy=cmd[:,1].mean(),wz=cmd[:,2].mean(),actual_m=np.linalg.norm(pos[-1,:2]-pos[0,:2]))
        for name in names:
            path,_=rollout(hh,cmd,pos[0],2,model(name))
            q[name+'_pred_m']=np.linalg.norm(path[-1,:2]-pos[0,:2])
        records.append(q)
if records:write_csv(R/'results/stall_replay.csv',records)
for r in records:print(r['trial'],*[round(float(v),5) for v in list(r.values())[1:]])
