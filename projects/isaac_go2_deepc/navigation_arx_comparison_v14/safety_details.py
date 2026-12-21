from models import *
from analyze import read_rows
from verify_robot_geometry import reconstruct
def details():
    out=[]
    for t in json.loads((R/'protocol.json').read_text())['trials']:
        f=R/'results'/t['name']
        if not (f/'selection_audit.json').exists():continue
        a=json.loads((f/'selection_audit.json').read_text())['summary']
        if not a['envelope_violation_physics_samples']:continue
        rows=read_rows(f/'physics_trace.csv')
        sel=np.flatnonzero([r['envelope_violation'] for r in rows]);assert len(sel)==a['envelope_violation_physics_samples']
        scene=json.loads((f/'scene_geometry.json').read_text())
        b=scene['safety_bounds']
        meta=json.loads((f/'collision_geometry.json').read_text())
        links=[shape['link'] for shape in meta['shapes'] for _ in shape['corners_link']]
        tr=np.load(f/'link_transforms.npz')['transforms'][sel].astype(float)
        xyz=reconstruct(tr,meta);delta=xyz-tr[:,meta['root_link_index'],None,:3]
        yaw=np.array([rows[i]['yaw'] for i in sel])[:,None];c=np.cos(yaw);s=np.sin(yaw)
        x=delta[:,:,0]*c+delta[:,:,1]*s;y=-delta[:,:,0]*s+delta[:,:,1]*c
        z=np.stack([b[0]-x,x-b[1],b[2]-y,y-b[3]],axis=2)
        i,j,k=np.unravel_index(np.argmax(z),z.shape)
        assert z.max()>1e-5
        out.append(dict(trial=t['name'],count=len(sel),max_mm=float(z.max()*1000),side=['xmin','xmax','ymin','ymax'][k],link=links[j],time=rows[sel[i]]['t'],min_gap=a['min_proxy_euclidean_gap_m']))
    print(out)
    (R/'results/envelope_details.json').write_text(json.dumps(out,indent=2))
if __name__=='__main__':details()
