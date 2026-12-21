"""Independent minimum clearance and motion tracks for the standalone playback."""
from room_results import *
from layout import build_layout,HEIGHT_BAND,BOUNDS
from analyze import check_geometry
def clearance(ph,scene):
    x,y,t=[np.array([a[k] for a in ph]) for k in ('x','y','yaw')]
    c=np.cos(t);s=np.sin(t)
    xmin,xmax,ymin,ymax=scene['safety_bounds']
    dx=np.array([xmin,xmax,xmax,xmin]);dy=np.array([ymin,ymin,ymax,ymax])
    px=x[:,None]+np.outer(c,dx)-np.outer(s,dy);py=y[:,None]+np.outer(s,dx)+np.outer(c,dy)
    xlo=px.min(1);xhi=px.max(1);ylo=py.min(1);yhi=py.max(1)
    best=np.minimum.reduce([xlo-BOUNDS[0],BOUNDS[1]-xhi,ylo-BOUNDS[2],BOUNDS[3]-yhi])
    nearest=np.full(len(x),'wall',dtype=object)
    for a in scene['components']:
        if not a['collide']:continue
        bx,by,bz=a['center'];w,h,d=a['size']
        if bz+d/2<=HEIGHT_BAND[0] or bz-d/2>=HEIGHT_BAND[1]:continue
        l,r,b,u=bx-w/2,bx+w/2,by-h/2,by+h/2
        ids=np.flatnonzero((xlo<r+best)&(xhi>l-best)&(ylo<u+best)&(yhi>b-best))
        if not len(ids):continue
        def gap(a,b,x0,x1,y0,y1):
            return np.hypot(np.maximum(np.maximum(x0-a,a-x1),0),np.maximum(np.maximum(y0-b,b-y1),0)).min(1)
        g=gap(px[ids],py[ids],l,r,b,u)
        a1=np.array([l,r,r,l])-x[ids,None];a2=np.array([b,b,u,u])-y[ids,None]
        nx=c[ids,None]*a1+s[ids,None]*a2;ny=-s[ids,None]*a1+c[ids,None]*a2
        g=np.minimum(g,gap(nx,ny,xmin,xmax,ymin,ymax))
        overlap=(nx.min(1)<xmax)&(nx.max(1)>xmin)&(ny.min(1)<ymax)&(ny.max(1)>ymin)&(xlo[ids]<r)&(xhi[ids]>l)&(ylo[ids]<u)&(yhi[ids]>b)
        g[overlap]=0.
        hit=g<best[ids]
        nearest[ids[hit]]=a['name'];best[ids[hit]]=g[hit]
    return best,nearest
def run(partial=False):
    check_geometry();out=[];data={}
    for z in plan['trials']:
        name=z['name'];f=D/name
        if partial and not (f/'selection_audit.json').is_file():continue
        result=load(f/'result.json');t0=result['goal_time']
        scene=load(f/'scene_geometry.json')
        ph=read_rows(f/'physics_trace.csv')
        gap,near=clearance(ph,scene)
        i=int(gap.argmin());a=load(f/'selection_audit.json')['summary']
        assert abs(gap[i]-a['min_proxy_euclidean_gap_m'])<1e-7,(name,gap[i],a['min_proxy_euclidean_gap_m'])
        ids=list(range(round(t0*200)-1,len(ph),20))+[i,len(ph)-1]
        out.append(dict(name=name,t_s=round(ph[i]['t']-t0,3),object=near[i],gap_m=float(gap[i]),x=ph[i]['x'],y=ph[i]['y'],yaw=ph[i]['yaw']))
        print(name,near[i],round(gap[i],4),out[-1]['t_s'])
        data[name]=dict(samples=[[round(ph[j]['t']-t0,3),*[round(ph[j][k],5) for k in ['x','y','yaw']],round(float(gap[j]),5),round(ph[j]['applied_vx'],4),round(ph[j]['applied_vy'],4)] for j in sorted(set(ids))],nearest=out[-1],replans=[round(e['t']-t0,1) for e in result['replans']])
    if not partial:
        save('closest.csv',out)
        (D/'tracks.json').write_text(json.dumps(data,separators=(',',':')))
if __name__=='__main__':run('--partial' in sys.argv)
