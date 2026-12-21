"""Estimated floor plan for visual review, not reconstructed measurements."""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from layout import SCENARIOS,BOUNDS,START,GOAL,build_layout,HEIGHT_BAND

HERE=Path(__file__).resolve().parent
HERE.joinpath('figures').mkdir(exist_ok=True)
plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False})
fig,axes=plt.subplots(3,1,figsize=(12,19),layout='constrained')
labels={'baseline':'기본 배치·주통로 약1.19m','pulled_chairs':'의자2개 각15cm 인출·주통로 약0.89m','blocked_main':'주통로 차단·다른 통로 탐색'}
for ax,case in zip(axes,SCENARIOS):
    for b in build_layout(case):
        x,y,z=b['center'];sx,sy,sz=b['size']
        if z-sz/2>=HEIGHT_BAND[1] or z+sz/2<=HEIGHT_BAND[0]:continue
        color='#91acb8' if b['family'] in ['seat','back'] else '#b6b2a4' if b['family']=='desktop' else '#d56d4b' if b['family']=='blocker' else '#777b7c'
        ax.add_patch(Rectangle((x-sx/2,y-sy/2),sx,sy,facecolor=color,edgecolor='#666b6e',lw=.4,alpha=.8))
    ax.scatter(*START,marker='o',s=70,c='#347ab4',label='입구 안쪽 시작',zorder=5)
    ax.scatter(*GOAL,marker='*',s=130,c='#218657',label='뒤편 목적지',zorder=5)
    ax.set(xlim=(BOUNDS[0]-.3,BOUNDS[1]+.3),ylim=(BOUNDS[2]-.3,BOUNDS[3]+.3),
           aspect='equal',title=labels[case],xlabel='x [m] · 입구→뒤편',ylabel='y [m]')
    ax.grid(alpha=.2);ax.legend(loc='upper left')
fig.savefig(HERE/'figures/estimated_layout.png',dpi=140)
print('ESTIMATED_LAYOUT_WRITTEN')
