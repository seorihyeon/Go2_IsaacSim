"""Predeclare pure response and same-prefix interventions; never edit v8 controllers."""
from pathlib import Path
import sys,json,csv,hashlib,shutil
ROOT=Path(__file__).resolve().parent;BASE=ROOT.parent/'navigation_mppi_sync_v8';sys.path.insert(0,str(BASE))
from trace_io import read,seq,np
from analyze_existing import rows_of,DELTA
def ramp(target,previous,n):
    previous=np.array(previous,float);out=[]
    for _ in range(n):previous=previous+np.clip(np.array(target)-previous,-DELTA,DELTA);out.append(previous.tolist())
    return out
def main():
    assert not (ROOT/'probe_protocol.json').exists();jobs=[]
    for mode in ['original','mean','best']:
        name=f'eval8141_{mode}_reverse_goal_baseline';folder=BASE/'results'/name;rows=rows_of(folder/'trace.csv')
        frame_path=next(p for p in (BASE/'results'/(name+'_optimizer')).glob('*.gz') if int(read(p)['arrays']['sync'].ravel()[0])==80)
        frame=read(frame_path);a=frame['arrays'];prefix=[[r['applied_'+axis] for axis in ['vx','vy','wz']] for r in rows[:80]]
        actual=[[r['applied_'+axis] for axis in ['vx','vy','wz']] for r in rows[80:109]]
        final=seq(a,'final')[1:].tolist();assert len(actual)==len(final)==29
        for arm,commands in [('actual_future',actual),('frozen_plan',final),('pure_reverse29',ramp([-.15,0,0],prefix[-1],29)),('pure_reverse80',ramp([-.15,0,0],prefix[-1],80))]:
            jobs.append(dict(name=mode+'_'+arm,source=name,mode=mode,branch_id=80,prefix=prefix,commands=commands,arm=arm,reference_frame=frame_path.relative_to(BASE).as_posix(),repetition=1))
    source='eval8141_original_reverse_goal_baseline';rows=rows_of(BASE/'results'/source/'trace.csv')
    prefix=[[r['applied_'+axis] for axis in ['vx','vy','wz']] for r in rows[:30]]
    for rep in [1,2]:
        speeds=[0.,-.10,-.13,-.15] if rep==1 else [-.15,-.13,-.10,0.]
        for speed in speeds:
            jobs.append(dict(name=f'pure_r{rep}_{abs(speed):.2f}',source=source,mode='original',branch_id=30,prefix=prefix,
                commands=ramp([speed,0,0],[0,0,0],80),arm='pure_sweep',target=speed,repetition=rep))
    for job in jobs:
        u=np.array(job['commands']);previous=np.vstack([np.array(job['prefix'][-1:]),u[:-1]])
        assert np.all(u>=[-.150001,-.200001,-.700001]) and np.all(u<=[.300001,.200001,.700001])
        assert np.max(np.linalg.norm(u[:,:2],axis=1))<=.300001
        # Actual trace can contain emergency zeros; preserve, do not project them.
        job['drive_rate_violation_steps']=int(np.any(np.abs(u-previous)>DELTA+2e-6,axis=1).sum())
    protocol=dict(scope='native simulation only; no Nav2/controller modifications; identical physical scene/colliders/policy',
        date='2026-12-11',jobs=jobs,settle_s=2,stop_s=2,dt=.1,physics_dt=.005,
        frame_rule='seed8141, exactly t=8.0s for each controller; no selection by intervention outcome',
        sweep_rule='zero/-0.10/-0.13/-0.15, eight seconds, two reset repetitions with reversed order',
        notes=['All native processes start fresh and replay the same observed physical prefix',
               'Envelope violations are logged as in historical response probes; collision or fall stops drive',
               'Immediate zero at end is a diagnostic stop, not a proof of slew-safe stopping',
               'Pure reverse is a plant intervention, not a fair alternative navigation controller'])
    (ROOT/'probe_protocol.json').write_text(json.dumps(protocol,indent=2),encoding='utf-8')
    for name in ['python.cmd','run_hidden.py']:shutil.copy2(BASE/name,ROOT/name)
    source_code=(BASE/'run_navigation.py').read_text();setup=source_code[:source_code.index('    transport = socket.create_connection')]
    setup=setup.replace('from pathlib import Path','from pathlib import Path\nimport sys\nsys.path.insert(0,str(Path(__file__).resolve().parent.parent/"navigation_mppi_sync_v8"))',1)
    setup=setup.replace("parser.add_argument('--output', type=Path, required=True)","parser.add_argument('--output', type=Path, required=True)\nparser.add_argument('--spec',type=Path,required=True)")
    step=source_code[source_code.index('    def physical_step(phase):'):source_code.index('    # Trial identifier only:')]
    body='''    spec=json.loads(args.spec.read_text(encoding='utf-8'))
    for phase,commands in [('prefix',spec['prefix']),('drive',spec['commands']),('stop',[[0.,0.,0.]]*20)]:
        if phase=='drive':
            bounds,root,links,world=envelope.sample()
            np.save(args.output/'branch_links.npy',links)
            record['branch_frame']=len(physics_rows);record['branch_pose']=pose()[0].tolist()
        stopped=False
        for value in commands:
            command=np.array(value,dtype=np.float32)
            for j in range(20):
                physical_step(phase)
                if j%4==0:RenderingManager.render()
            if phase=='drive' and (min(r['clearance'] for r in physics_rows[-20:])<0 or abs(physics_rows[-1]['roll'])>.8 or abs(physics_rows[-1]['pitch'])>.8 or physics_rows[-1]['height']<.1):
                stopped=True;break
        if phase=='drive':record['drive_stopped_for_collision_or_fall']=stopped
    record.update(status='probed',arm=spec['arm'],source=spec['source'],spec=str(args.spec),
        final_pose=pose()[0].tolist(),physical_steps=len(physics_rows),real_robot_access=False)
'''
    tail=source_code[source_code.index('except BaseException:'):]
    (ROOT/'run_probe.py').write_text(setup+step+body+tail,encoding='utf-8')
    digest={name:hashlib.sha256((BASE/name).read_bytes()).hexdigest() for name in ['run_navigation.py','robot_envelope.py','runtime_geometry.py','footprint.py','geometry_profiles.json','layout.py']}
    (ROOT/'evidence/inherited_sources.json').write_text(json.dumps(digest,indent=2),encoding='utf-8')
    print('PREDECLARED_NATIVE_PROBES',len(jobs))
if __name__=='__main__':main()
