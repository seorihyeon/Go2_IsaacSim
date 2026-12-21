"""Uniform tighter replay of seven representative candidates for every completed frame."""
from precision_audit import reconstruct
from room_results import D,plan,load,save,read,np,sys
import time
def run():
    out=[];idx=[0,5,22,44,449,450,1999]
    for t in plan['trials']:
        n=t['name']
        if '--follow' in sys.argv:
            end=time.monotonic()+480
            while not (D/(n+'_sync.json')).is_file():
                assert time.monotonic()<end
                time.sleep(4)
        obs={x['id']:x for x in load(D/(n+'_sync.json'))['observations']}
        errors=[]
        for p in (D/(n+'_optimizer')).glob('cycle_*.bin.gz'):
            a=read(p)['arrays'];k=int(a['sync'].ravel()[0])
            ref=reconstruct(a,obs[k]['applied'],idx)
            y=np.stack([a['candidate_'+key][idx] for key in ('vx','vy','wz')],axis=-1)
            errors.append(float(abs(y-ref).max()))
        assert max(errors)<1.e-7,(n,max(errors))
        print(n,len(errors),max(errors),flush=True)
        out.append(dict(name=n,frames=len(errors),max_abs_error=max(errors),candidate_count_per_frame=len(idx)))
    save('precision_all.csv',out)
if __name__=='__main__':run()
