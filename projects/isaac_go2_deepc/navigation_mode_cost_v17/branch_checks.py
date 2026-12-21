"""Independent examples and paired comparison at the first identical candidate bank."""
from models import *
from trace_io import read,candidates,softmax
from mode_paths import expected,branches
from response_numpy import model
from events import write_csv
def examples():
    a={}
    for i,(p,c) in enumerate([([.75,.25,0],[0,8,3]),([0,.5,0],[2,2,7]),([.25,.25,1],[12,4,8])]):
        k=f'mode{i}_'
        a[k+'weight']=np.array(p);a[k+'cost']=np.array(c)
        for f in ['Constraint','Cost','Goal','PathAlign','PathFollow']:
            a[k+'critic_'+f+'Critic']=np.array(c) if f=='Goal' else np.zeros(3)
    np.testing.assert_allclose(expected(a),[3.,4.,8.])
    # A unit target with equally likely endpoints at 0 and 2 m has mean-path cost 0 but expected error 1.
    for i in range(3):
        a[f'mode{i}_weight']=np.full(3,[.5,0.,.5][i],dtype=float)
        a[f'mode{i}_cost']=a[f'mode{i}_critic_GoalCritic']=np.ones(3)
    np.testing.assert_allclose(expected(a),1.)
    assert abs((0+2)/2-1)==0
    a['mode1_weight'][0]=.5
    try:expected(a)
    except AssertionError:pass
    else:raise AssertionError('unbalanced mass accepted')
def paired():
    trials=json.loads((R/'protocol.json').read_text())['trials']
    data=[]
    def first(t):
        folder=R/'results'/(t['name']+'_optimizer')
        file=min(folder.glob('cycle_*.bin.gz'),key=lambda p:int(p.name.split('_')[1].split('.')[0]))
        return read(file)['arrays']
    for t in trials:
        if t['arm']!='branch':continue
        b=first(t)
        a=first(next(r for r in trials if r['arm']=='imm' and r['mission']==t['mission'] and r['seed']==t['seed']))
        np.testing.assert_array_equal(candidates(a),candidates(b))
        for k in ['physical_history','trajectory_x','trajectory_y','trajectory_yaw','metadata']:
            np.testing.assert_allclose(a[k],b[k],atol=2.e-6)
        same=all(np.array_equal(a[k],b[k]) for k in ['costmap','map_geometry','scored_path_x','scored_path_y','scored_path_yaw'])
        u=candidates(b)[:,np.minimum(np.arange(30)+1,29)]
        q,p=branches(b['physical_history'].reshape(6,9),u,b['metadata'].ravel()[:3],model('imm'))
        for i in range(3):
            pre=f'mode{i}_'
            np.testing.assert_allclose(q[:,-1,i,3:],b[pre+'endpoint'],atol=5e-5)
            np.testing.assert_allclose(p[:,:,i].mean(1),b[pre+'weight'].ravel(),atol=5e-5)
            err=np.linalg.norm(q[:,:,i,3:5]-b['metadata'].ravel()[3:5],axis=-1)
            np.testing.assert_allclose(5*err.mean(1),b[pre+'critic_GoalCritic'].ravel(),atol=1.e-4)
        ca=a['total_cost'].ravel();cb=b['total_cost'].ravel()
        np.testing.assert_allclose(cb,expected(b),rtol=2e-5,atol=5e-4)
        wa=a['weights'].ravel();wb=b['weights'].ravel()
        x=a['returned_command'].ravel();y=b['returned_command'].ravel()
        mass=[float(wb@b[f'mode{i}_weight'].ravel()) for i in range(3)]
        data.append(dict(seed=t['seed'],mission=t['mission'],map_path_exact=same,
            changed=int(np.sum(abs(ca-cb)>1e-4)),median_cost_delta=float(np.median(abs(ca-cb))),
            probability_tv=float(np.sum(abs(wa-wb))/2),old_best=int(np.argmin(ca)),new_best=int(np.argmin(cb)),
            dv_xy=float(np.linalg.norm(y[:2]-x[:2])),dw=float(y[2]-x[2]),p_stall=mass[0],p_transition=mass[1],p_move=mass[2]))
    assert len(data)==9
    write_csv('initial_pairs.csv',data)
    print('same maps',sum(d['map_path_exact'] for d in data),'cost changed',sum(d['changed'] for d in data),'TV',np.median([d['probability_tv'] for d in data]))
if __name__=='__main__':
    import sys
    examples()
    if '--paired' in sys.argv:paired()
