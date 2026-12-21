"""Independent native prefix, geometry, response and frozen-plan checks."""
from pathlib import Path
import sys,json,argparse,math
ROOT=Path(__file__).resolve().parent;BASE=ROOT.parent/'navigation_mppi_sync_v8';sys.path.insert(0,str(BASE))
from trace_io import np
from verify_robot_geometry import verify as geometry_verify
from analyze_existing import rows_of,model_rollout

def main(partial=False):
    summaries=[];protocol=json.loads((ROOT/'probe_protocol.json').read_text());cache={}
    extension=ROOT/'probe_extension.json'
    if extension.exists():protocol['jobs']+=json.loads(extension.read_text())['jobs']
    for job in protocol['jobs']:
        folder=ROOT/'results/probes'/job['name']
        if partial and not (folder/'result.json').exists():continue
        result=json.loads((folder/'result.json').read_text());assert result['status']=='probed' and not result.get('error')
        rows=rows_of(folder/'physics_trace.csv');scene=json.loads((folder/'scene_geometry.json').read_text())
        with np.load(folder/'link_transforms.npz') as f:links=f['transforms'].astype(float)
        if job['source'] not in cache:
            parent=BASE/'results'/job['source'];parent_rows=rows_of(parent/'trace.csv')
            with np.load(parent/'link_transforms.npz') as f:reference=f['transforms'].astype(float)
            cache[job['source']]=(parent_rows,reference)
        parent_rows,reference=cache[job['source']];prefix=20*len(job['prefix']);drive=[r for r in rows if r['phase']=='drive'];stop=[r for r in rows if r['phase']=='stop']
        assert all(abs(r['t']-(i+1)*.005)<1e-8 for i,r in enumerate(rows))
        assert prefix==result['branch_frame'] and len(stop)==400 and len(drive)%20==0
        assert np.max(np.abs(links[:prefix]-reference[:prefix]))<2e-6,('prefix state mismatch',job['name'])
        future_error=None
        if job['arm']=='actual_future':
            end=prefix+len(drive);future_error=float(np.max(np.abs(links[:end]-reference[:end])))
            assert future_error<2e-6,('actual continuation differs',job['name'],future_error)
        g=geometry_verify(folder,rows,scene)
        p0=np.array([rows[prefix-1][k] for k in ['x','y','yaw']]);truth=np.array([[r[k] for k in ['x','y','yaw']] for r in drive])
        v0=[parent_rows[job['branch_id']-1][axis] for axis in ['vx','vy','wz']];v0=np.where(np.abs(v0)>.001,v0,0.)
        commands=np.array(job['commands'][:len(drive)//20]);prediction=model_rollout(p0,v0,commands)
        sampled=truth[19::20];assert len(prediction)==len(sampled)
        current=np.array([[r[k] for k in ['x','y','yaw']] for r in rows[prefix-1:prefix+len(drive)]])
        delta=current[1:,:2]-current[:-1,:2];yaw=current[1:,2]
        body_vx=(np.cos(yaw)*delta[:,0]+np.sin(yaw)*delta[:,1])/.005
        steady=body_vx[len(body_vx)//2:]
        d0=float(np.linalg.norm(p0[:2]-[.6,0]));distances=np.linalg.norm(truth[:,:2]-[.6,0],axis=1)
        entered=np.flatnonzero(distances<=.25)
        stop_delta=np.array([[r['x'],r['y']] for r in stop])-truth[-1,:2]
        # Check each actual applied hold against predeclared spec, not a command callback.
        expected=np.array(job['prefix']+job['commands'][:len(drive)//20]+[[0.,0.,0.]]*20)
        expected=np.repeat(expected,20,axis=0);actual=np.array([[r['applied_'+axis] for axis in ['vx','vy','wz']] for r in rows])
        assert np.max(np.abs(expected-actual))<3e-8
        holds=actual[prefix:prefix+len(drive):20];previous=actual[prefix-1]
        changes=np.diff(np.vstack([previous,holds]),axis=0)
        rate_violations=int(np.any(np.abs(changes)>[.060002,.040002,.150002],axis=1).sum())
        assert rate_violations==job['drive_rate_violation_steps']
        assert np.all(actual>=[-.150001,-.200001,-.700001]) and np.all(actual<=[.300001,.200001,.700001])
        assert np.max(np.linalg.norm(actual[:,:2],axis=1))<=.300001
        summary=dict(name=job['name'],arm=job['arm'],source=job['source'],target=job.get('target'),repetition=job['repetition'],
            drive_s=len(drive)*.005,prefix_max_link_error=float(np.max(np.abs(links[:prefix]-reference[:prefix]))),actual_future_link_error=future_error,
            drive_rate_violation_steps=rate_violations,
            initial_goal_error_m=d0,drive_goal_progress_m=d0-float(distances[-1]),min_goal_error_m=float(distances.min()),
            entered_goal_tolerance_s=float((entered[0]+1)*.005) if len(entered) else None,
            body_reverse_steady_speed_mps=-float(steady.mean()),net_displacement_m=float(np.linalg.norm(truth[-1,:2]-p0[:2])),
            final_drive_pose=truth[-1].tolist(),predicted_final_pose=prediction[-1].tolist(),
            predicted_goal_progress_m=d0-float(np.linalg.norm(prediction[-1,:2]-[.6,0])),
            prediction_endpoint_error_m=float(np.linalg.norm(prediction[-1,:2]-truth[-1,:2])),
            stop_max_displacement_m=float(np.linalg.norm(stop_delta,axis=1).max()),
            obstacle_overlap_samples=sum(r['clearance']<0 for r in rows),fallen_samples=sum(abs(r['roll'])>.8 or abs(r['pitch'])>.8 or r['height']<.1 for r in rows),
            drive_stopped_for_collision_or_fall=result['drive_stopped_for_collision_or_fall'],**g)
        (folder/'verification.json').write_text(json.dumps(summary,indent=2),encoding='utf-8');summaries.append(summary)
        print('VERIFIED',job['name'],'prefix',summary['prefix_max_link_error'],'drive',round(summary['drive_goal_progress_m'],3),'steady',round(summary['body_reverse_steady_speed_mps'],3),flush=True)
    (ROOT/'results/probe_summary.json').write_text(json.dumps(summaries,indent=2),encoding='utf-8')
    if not partial:assert len(summaries)==len(protocol['jobs'])
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--partial',action='store_true');args=p.parse_args();main(args.partial)
