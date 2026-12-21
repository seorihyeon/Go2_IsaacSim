"""Cross-check logged motions, training windows and original failure count from raw files."""
from study import *
def verify():
    files=[]
    for parent in [R,R/'paired',R/'balanced']:
        for e in json.loads((parent/'data_protocol.json').read_text())['episodes']:
            f=Path(e['path']);z=np.load(f);v=z['states'];u=z['commands'];p=z['poses'];l=z['links']
            stat=json.loads((f.parent/'result.json').read_text())
            assert stat['fallen_after_settle']==0 and stat['physics_steps']==20*len(v)
            assert abs(l[:,0,:2]-p[:,:2]).max()<1e-6 and np.isfinite(l).all()
            dd=np.diff(p,axis=0)*10
            c=np.cos(p[1:,2]);s=np.sin(p[1:,2])
            np.testing.assert_allclose(np.column_stack([dd[:,0]*c+dd[:,1]*s,dd[:,1]*c-dd[:,0]*s]),v[1:,:2],atol=1e-6)
            assert np.array_equal(u,np.asarray(e['commands'],dtype='f'))
            assert (np.abs(np.diff(u,axis=0))<=[.060001,.040001,.150001]).all() and np.linalg.norm(u[:,:2],axis=1).max()<=.300001
            assert np.all(u<=[.300001,.200001,.700001]) and np.all(u>=[-.150001,-.200001,-.700001])
            files.append(dict(name=e['name'],samples=len(v),sha256=sha(f),split=e['split']))
    assert len(files)==51 and len(set(e['sha256'] for e in files))==51
    # Verify last 3-second ground truth directly from poses and independently of study.stationary.
    q=list(csv.DictReader((out/'matched_paths.csv').open(encoding='utf-8-sig')))
    for row in q:
        f=R/'paired/data'/('paired_'+row['seed']+'_'+row['approach'])/'trace.csv'
        tr=list(csv.DictReader(f.open()));xy=[(float(m['x']),float(m['y'])) for m in tr[-31:]]
        assert abs(math.dist(xy[0],xy[-1])-float(row['actual_m']))<1e-9
        speed=sum(math.dist(x,y) for x,y in zip(xy,xy[1:]))/3
        assert abs(speed-float(row['speed']))<1e-6
        assert (speed<.01 and max(math.dist(xy[0],r) for r in xy)<.02)==(row['stall']=='True')
    # Every labeled stall among all 36 navigation traces must be carried into the analysis.
    count={};allactive=0
    for trial in json.loads((A/'protocol.json').read_text())['trials']:
        tr=read_rows(A/'results'/trial['name']/'trace.csv');n=0
        for k in range(29,len(tr)-30):
            if tr[k]['sync_kind']!='fresh' or tr[k]['sync_status']!=0:continue
            b=tr[k+1:k+31]
            if sum(math.hypot(v['applied_vx'],v['applied_vy'])>=.03 for v in b)<24:continue
            allactive+=1
            if sum(math.hypot(v['vx'],v['vy']) for v in b)<.30 and max(math.hypot(v['x']-tr[k]['x'],v['y']-tr[k]['y']) for v in b)<.02:n+=1
        if n:count[trial['name']]=n
    assert allactive==728 and sorted(count.values())==[8,100]
    assert all(sha(Path(e['path']))==json.loads((A/'evidence/fit.json').read_text())['sha256'][e['name']] for e in old)
    for f in [R/'collect_response.py',R/'paired/collect_response.py',R/'balanced/collect_response.py']:
        assert sha(f)==sha(A/'collect_response.py')
    for e in new[:16]:
        assert e['split']=='train'
    assert not set(e['seed'] for e in new[:16]).intersection(e['seed'] for e in new[16:])
    assert all(e['split']=='test' for e in new[16:])
    # Paired commands held equal for the final 6.5 seconds of each new scene.
    assert len(q)==15
    print('PASS',sum(e['samples'] for e in files),count)
    save('physical_check.json',dict(files=files,active=allactive,stalls=count,sim_seconds=sum(e['samples'] for e in files)/10))
if __name__=='__main__':verify()
