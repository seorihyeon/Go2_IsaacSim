from score import *
def analyze(key,b,f):
    g=(f[:,:,2]-radii)*1000
    print(key,len(g),round(float(b[-1,0]-b[0,0]),3),'maxmm',g.max(0).round(2),'minmm',g.min(0).round(2),'height',round(float(b[:,2].mean()),4),'contact %, all',round(100*(g.max(1)<1).mean(),2))
for p in sorted((out/'raw').glob('up_00*')):
    b,f,s=load(p)
    analyze(p.stem,b[480:s],f[480:s])
    if p.stem=='up_00_50_100_+00':analyze('steady',b[620:950],f[620:950])
for prev in ['navigation_reverse_v6/results/response_sweep','navigation_room_noise_v19/results/room9871_piece_refit_room_baseline']:
    path=out.parent/prev
    g=json.loads((path/'collision_geometry.json').read_text())
    assert [i.split('/')[-1] for i in g['link_paths']]==[i.split('/')[-1] for i in geom['link_paths']]
    for pp in sorted(path.glob('r1_forward*/link_transforms.npz'))+list(path.glob('link_transforms.npz')):
        data=np.load(pp)['transforms'].astype(float)
        fs=data[:,[s['link_index'] for s in feet]]
        q=fs[:,:,3:6]
        xyz=fs[:,:,:3]+centers+2*np.cross(q,np.cross(q,centers)+fs[:,:,6:7]*centers)
        if 'v6' in prev:analyze(pp.parent.name,data[550:1100,0],xyz[550:1100])
        else:
            a=data[:,0,:3]
            c=np.linalg.norm(a[300:,:2]-a[:-300,:2],axis=1).argmax()
            print('v19',c,np.linalg.norm(a[c+300,:2]-a[c,:2]))
            analyze(pp.parent.name,a[c:c+301],xyz[c:c+301])
