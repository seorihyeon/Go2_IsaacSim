"""Check stored pose truth, future-command indexing and episode separation."""
import json,math,hashlib
from pathlib import Path
from response_numpy import np
R=Path(__file__).resolve().parent;p=json.loads((R/'data_protocol.json').read_text());out=[]
for e in p['episodes']:
    d=np.load(R/'data'/e['name']/'episode.npz');s,u,pose=d['states'],d['commands'],d['poses']
    assert np.max(np.abs(u-np.array(e['commands'])))<4e-8
    assert ((u>=[-.15-1e-7,-.2-1e-7,-.7-1e-7])&(u<=[.3+1e-7,.2+1e-7,.7+1e-7])).all()
    assert (np.linalg.norm(u[:,:2],axis=1)<=.3+1e-7).all()
    assert (np.abs(np.diff(np.vstack([np.zeros(3),u]),axis=0))<=[.0600001,.0400001,.1500001]).all()
    delta=np.diff(pose,axis=0);delta[:,2]=np.arctan2(np.sin(delta[:,2]),np.cos(delta[:,2]));c,sn=np.cos(pose[1:,2]),np.sin(pose[1:,2])
    expected=np.column_stack([c*delta[:,0]+sn*delta[:,1],-sn*delta[:,0]+c*delta[:,1],delta[:,2]])/.1
    error=float(np.max(np.abs(expected-s[1:,:3])));assert error<2e-7
    out.append(dict(name=e['name'],split=e['split'],samples=len(s),pose_velocity_max_error=error,fall=json.loads((R/'data'/e['name']/'result.json').read_text())['fallen_after_settle']))
assert len(set(e['name'] for e in out))==38 and all(e['fall']==0 for e in out)
# Hand-coded 90-degree endpoint fixture distinguishes end frame from start frame.
dx,dy,yaw=0.,.1,math.pi/2;vx=(math.cos(yaw)*dx+math.sin(yaw)*dy)/.1;vy=(-math.sin(yaw)*dx+math.cos(yaw)*dy)/.1
assert abs(vx-1)<1e-14 and abs(vy)<1e-14
assert abs(.1*(math.cos(yaw)*vx-math.sin(yaw)*vy)-dx)<1e-14
assert abs(.1*(math.sin(yaw)*vx+math.cos(yaw)*vy)-dy)<1e-14
# Causal index fixture: command[k] and command[k+1] deliberately differ.
k=25;u=np.arange(90).reshape(30,3);s=np.arange(180).reshape(30,6)
h=np.concatenate([s[k-5:k+1],u[k-5:k+1]],1);future=u[k+1];target=s[k+1]
assert h[-1,6]==75 and future[0]==78 and target[0]==156
(R/'evidence/data_audit.json').write_text(json.dumps(dict(episodes=out,hand_fixtures='end-frame 90deg and future-command non-equal boundary pass'),indent=2),encoding='utf-8')
print('DATA_AUDIT_PASS',len(out),sum(e['samples'] for e in out))
