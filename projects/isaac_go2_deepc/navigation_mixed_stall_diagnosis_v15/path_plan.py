from study import *
import shutil
root=R/'paired'
root.mkdir()
for f in ['run_hidden.py','settings.py','python.cmd','robot_envelope.py','collect_response.py']:shutil.copyfile(R/f,root/f)
(root/'data').mkdir();(root/'work').mkdir()
# Equal clock, reset and steady command. The preceding movement alone varies.
tr=nav('reverse_near')['commands']
base=tr[109:139].mean(0)
eps=[]
def ramp(start,target,N):
    y=np.array(start,dtype=float);out=[]
    for _ in range(N):
        y+=np.clip(target-y,[-.059999,-.039999,-.149999],[.059999,.039999,.149999]);out.append(y.copy().tolist())
    return out
for j in range(5):
    seed=37100+j;g=np.random.default_rng(seed)
    target=base if j==0 else base+g.uniform([-.005,-.009,-.017],[.005,.009,.017])
    for kind in ['rest','logged','spin']:
        zero=[0.,0.,0.]
        prefix=[zero]*50
        if kind=='logged':prefix+=tr[30:80].tolist()
        if kind=='spin':prefix+=ramp(zero,np.array([-.145,-.1,-.65]),50)
        if kind=='rest':prefix+=[zero]*50
        seq=prefix+ramp(prefix[-1],target,70)
        assert np.all(np.abs(np.diff(seq,axis=0))<=[.060001,.040001,.150001])
        name=f'paired_{seed}_{kind}'
        eps.append(dict(name=name,seed=seed,kind=kind,split='diagnosis_only',target=target.tolist(),commands=seq,path=str(root/'data'/name/'episode.npz')))
assert len(eps)==15
(root/'data_protocol.json').write_text(json.dumps(dict(episodes=eps,collection_episodes=[e['name'] for e in eps],purpose='Post hoc, no fitting. Compare final three seconds at identical command, preceding 0.6 and 1.8s commands also identical. All prefixes same run length.')))
