from pathlib import Path
import json,math
from trace_io import read,seq,META,np
from audit_common import project,free_rollout,free_pose,footprint_bounds,DELTA
R=Path(__file__).resolve().parent;parent=R.parent/'navigation_mppi_sync_v8';n=0;changed=[]
for folder in sorted((parent/'results').glob('*_original_*_optimizer')):
    for p in folder.glob('cycle_*.bin.gz'):
        a=read(p)['arrays'];m=dict(zip(META,a['metadata'].ravel()));pose=[m['x'],m['y'],m['yaw']];v=np.array([m['speed_vx'],m['speed_vy'],m['speed_wz']]);u=project(seq(a,'shadow_pre_0'),a['sync'].ravel()[4:7],1)
        g=a['map_geometry'].ravel().astype(float);geom=[g[0]+g[1],g[2]+g[3],g[4]+g[5]];grid=a['costmap'];bounds=footprint_bounds()
        old=free_rollout(u,pose,v,grid,geom,bounds,1);x,y,yaw=pose
        good=free_pose(x,y,yaw,grid,geom,bounds)
        for cmd in np.concatenate([u[1:],u[-1:]]):
            v=np.clip(cmd,v-DELTA,v+DELTA);c,s=math.cos(yaw),math.sin(yaw);x+=.1*(c*v[0]-s*v[1]);y+=.1*(s*v[0]+c*v[1]);yaw+=.1*v[2];good=good and free_pose(x,y,yaw,grid,geom,bounds)
        if old!=good:changed.append(str(p.relative_to(parent)))
        n+=1
assert n>0
(R/'evidence/baseline_guard_parity.json').write_text(json.dumps(dict(frames=n,changed=changed,passed=not changed,scope='stored v8 original pre-guard plans only; not a theorem for other trajectories; all guards now 3s'),indent=2),encoding='utf-8')
assert not changed,changed[:5];print('BASELINE_3S_GUARD_PARITY_PASS',n)
