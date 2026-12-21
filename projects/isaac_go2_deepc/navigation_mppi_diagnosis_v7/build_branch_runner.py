"""Derive identical native setup/physics stepping for controlled command replay."""
from pathlib import Path
HERE=Path(__file__).resolve().parent
source=(HERE/'run_navigation.py').read_text(encoding='utf-8')
setup=source[:source.index('    transport = socket.create_connection')]
setup=setup.replace("parser.add_argument('--output', type=Path, required=True)","parser.add_argument('--output', type=Path, required=True)\nparser.add_argument('--branch-spec',type=Path,required=True)")
step=source[source.index('    def physical_step(phase):'):source.index('    # Trial identifier only:')]
body='''    branch=json.loads(args.branch_spec.read_text(encoding='utf-8'))
    for phase,commands in [('prefix',branch['prefix']),('branch',branch['commands']),('stop',[[0.,0.,0.]]*20)]:
        if phase=='branch':
            bounds,root,links,world=envelope.sample()
            np.save(args.output/'branch_links.npy',links)
            record['branch_frame']=len(physics_rows)
            record['branch_pose']=pose()[0].tolist()
        for value in commands:
            command=np.array(value,dtype=np.float32)
            for j in range(20):
                physical_step(phase)
                if j%4==0:RenderingManager.render()
    record.update(status='replayed',arm=branch['arm'],source=branch['source'],cycle_id=branch['cycle_id'],
                  branch_spec=str(args.branch_spec),final_pose=pose()[0].tolist(),physical_steps=len(physics_rows))
'''
tail=source[source.index('except BaseException:'):]
(HERE/'run_branch.py').write_text(setup+step+body+tail,encoding='utf-8',newline='\n')
print('IDENTICAL_NATIVE_SETUP_BRANCH_RUNNER_READY')
