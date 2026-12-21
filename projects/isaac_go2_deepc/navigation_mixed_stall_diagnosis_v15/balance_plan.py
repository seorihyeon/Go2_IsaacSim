from study import *
import shutil
root=R/'balanced';root.mkdir()
for f in ['run_hidden.py','settings.py','python.cmd','robot_envelope.py','collect_response.py']:shutil.copyfile(R/f,root/f)
(root/'data').mkdir();(root/'work').mkdir()
episodes=[]
# Replace only steady-window records in training. No command from paired diagnostics.
for e in new[:8]:
    goal=e['stages'][0]['target'];z=np.zeros(3);cmd=[z.tolist()]*28
    for n,target in [(50,[-.145,-.10,-.65]),(73,goal)]:
        for _ in range(n):
            z=z+np.clip(target-z,[-.05999,-.03999,-.14999],[.05999,.03999,.14999])
            cmd.append(z.tolist())
    name=e['name']+'_alt'
    assert np.array_equal(np.array(cmd[-65:],dtype='f'),np.array(e['commands'][53:118],dtype='f'))
    episodes.append(dict(name=name,seed=e['seed'],split='train',source=e['name'],commands=cmd,path=str(root/'data'/name/'episode.npz')))
(root/'data_protocol.json').write_text(json.dumps(dict(episodes=episodes,collection_episodes=[e['name'] for e in episodes],design='Post hoc, same training commands. Swap k=58..87 for k=91..120 (30 windows per profile); no episode concatenation. All history and future commands byte identical. No training on test or v14 trace.')))
