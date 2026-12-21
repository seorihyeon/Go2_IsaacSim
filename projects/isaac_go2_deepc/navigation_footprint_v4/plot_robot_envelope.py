"""Show the actual27 conservative collider boxes in the horizontal body frame."""
from pathlib import Path
import csv,json,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from verify_robot_geometry import reconstruct
HERE=Path(__file__).resolve().parent
folder=HERE/'results/calibration'
metadata=json.loads((folder/'collision_geometry_analytic.json').read_text())
with (folder/'bounds.csv').open() as f:rows=list(csv.DictReader(f))
with np.load(folder/'link_transforms.npz') as f:poses=f['transforms']
def hull(points):
    points=sorted(set(map(tuple,points)))
    def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    lower=[];upper=[]
    for p in points:
        while len(lower)>=2 and cross(lower[-2],lower[-1],p)<=0:lower.pop()
        lower.append(p)
    for p in points[::-1]:
        while len(upper)>=2 and cross(upper[-2],upper[-1],p)<=0:upper.pop()
        upper.append(p)
    return lower[:-1]+upper[:-1]
stand=next(i for i,r in enumerate(rows) if r['phase']=='stand' and float(r['t'])>=3.)
forward=max((i for i,r in enumerate(rows) if r['phase']=='forward'),key=lambda i:float(rows[i]['ymax'])-float(rows[i]['ymin']))
turn=max((i for i,r in enumerate(rows) if r['phase'].startswith('turn_')),key=lambda i:float(rows[i]['ymax'])-float(rows[i]['ymin']))
plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':10})
fig,axes=plt.subplots(1,3,figsize=(14,6),layout='constrained')
for ax,index,title in zip(axes,[stand,forward,turn],['정지','전진 명령0.3m/s','회전 명령0.7rad/s']):
    sample=poses[index:index+1].astype(np.float64);world=reconstruct(sample,metadata)[0]
    root=sample[0,metadata['root_link_index']];x,y,z,w=root[3:]
    yaw=np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z));delta=world[:,:2]-root[:2]
    body=np.column_stack((np.cos(yaw)*delta[:,0]+np.sin(yaw)*delta[:,1],-np.sin(yaw)*delta[:,0]+np.cos(yaw)*delta[:,1]))
    offset=0
    for shape in metadata['shapes']:
        n=len(shape['corners_link']);p=hull(body[offset:offset+n]);offset+=n
        color='#b24635' if 'foot' in shape['path'] else '#697c83' if '/base/' in shape['path'] or 'Head_' in shape['path'] else '#3d849a'
        ax.plot([v[0] for v in p+[p[0]]],[v[1] for v in p+[p[0]]],color=color,lw=1.1)
    ax.plot([-.53,.38,.38,-.53,-.53],[-.37,-.37,.39,.39,-.37],color='#348469',ls='--',lw=1,label='동결 기본 형상')
    ax.scatter(0,0,c='#222',marker='+',s=60);ax.grid(alpha=.2)
    ax.set(xlim=(-.62,.48),ylim=(-.45,.45),aspect='equal',xlabel='전후 x [m]',ylabel='좌우 y [m]',title=f'{title}\nt={float(rows[index]["t"]):.3f}s')
    ax.legend(fontsize=8,loc='lower right')
fig.suptitle('실제 충돌체 경계 상자의 수평 투영 · 발은 적색 · 시뮬레이션 보행 정책')
(HERE/'figures').mkdir(exist_ok=True);fig.savefig(HERE/'figures/collider_snapshots.png',dpi=160);plt.close(fig)
print('COLLIDER_SNAPSHOTS_WRITTEN')
