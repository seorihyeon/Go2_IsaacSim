"""Independent verification of noise, synchronized pose and controller outputs."""
from room_results import R,D,plan,load,save,read_rows,check,sha,np,math,sys,json,GOAL
import gzip,time,random,subprocess
REFERENCE=R.parent/plan['reference']
def noise_audit(t):
    n=t['name'];folder=D/n;result=load(folder/'result.json')
    assert not result.get('error') and result['noise']==plan['observation_noise']
    assert result['noise_seeds']==t['streams']
    rows=read_rows(folder/'trace.csv')
    assert sha(REFERENCE/'protocol.json')==plan['reference_protocol_sha256']
    assert sha(D/(n+'_sources')/'effective_nav2.yaml')==sha(REFERENCE/'results'/(n+'_sources')/'effective_nav2.yaml')==plan['nav2_sha256']
    a=load(D/(n+'_sync.json'))
    released={s['id']:s for s in a['observations']}
    bias=np.array(result['initial_bias'])
    assert abs(np.linalg.norm(bias[:2])-.04)<1.e-10 and abs(abs(math.degrees(bias[2]))-1)<1.e-10
    prev=np.array(result['initial_base'])+bias
    z=np.zeros(3);drift=[];errors=[];delays=[];rerr=[];missing=valid=0
    rho=math.exp(-.1/4)
    rng=random.Random(t['streams']['pose']);laser=random.Random(t['streams']['scan'])
    direction=rng.uniform(-math.pi,math.pi)
    assert np.allclose(bias,[.04*math.cos(direction),.04*math.sin(direction),rng.choice([-1,1])*math.pi/180])
    with gzip.open(folder/'scans.jsonl.gz','rt',encoding='utf8') as f:
        for j,(r,line) in enumerate(zip(rows,f,strict=True),1):
            raw=json.loads(line)
            true=np.array([r[k] for k in ('x','y','yaw')]);pose=np.array([r[k] for k in ('est_x','est_y','est_yaw')])
            z=rho*z+math.sqrt(1-rho**2)*np.array([rng.gauss(0,s) for s in [.02,.02,math.pi/300]])
            diff=pose-true;diff[2]=(diff[2]+math.pi)%(2*math.pi)-math.pi
            assert max(abs(diff-z-bias))<1e-10
            assert max(abs(pose-raw['reported_pose']))<1e-10
            d=(pose-prev);d[2]=(d[2]+math.pi)%(2*math.pi)-math.pi
            vel=(d[0]+1j*d[1])*np.exp(-1j*pose[2])/.1
            assert math.dist([vel.real,vel.imag,d[2]/.1],[r[k] for k in ('odom_vx','odom_vy','odom_wz')])<1e-9
            assert abs(math.dist(pose[:2],GOAL)-r['active_goal_distance'])<1e-8
            assert abs(math.dist(true[:2],GOAL)-r['goal_distance'])<1e-8
            prev=pose
            if j in released:assert math.dist(released[j]['pose'],pose)<1e-9
            errors.append([np.linalg.norm(diff[:2]),math.degrees(diff[2]),abs(vel-(r['vx']+1j*r['vy']))])
            assert len(raw['reported_ranges'])==len(raw['fused'])==721
            drops=[]
            for i,(u,v) in enumerate(zip(raw['fused'],raw['reported_ranges'])):
                loss=laser.random()<.02;dev=laser.gauss(0,.02)
                if u>=12:
                    assert v==12;continue
                valid+=1
                if loss:
                    assert v==12;drops.append(i);missing+=1
                else:
                    assert abs(v-max(.05,min(12.,u+dev)))<1e-11
                    rerr.append(v-u)
            assert drops==raw['drop_indices'] and len(drops)==r['dropped']
    err=np.array(errors);p,y,v=np.sqrt((err**2).mean(0))
    assert valid>0 and len(released)>0
    return dict(name=n,odom_samples=len(rows),observations=len(released),xy_rmse_cm=p*100,xy_max_cm=max(err[:,0])*100,
        yaw_rmse_deg=y,velocity_rmse_mps=v,laser_valid=valid,missing=missing,drop_pct=100*missing/valid,
        laser_rmse_cm=100*math.sqrt(np.mean(np.square(rerr))),laser_bias_cm=100*np.mean(rerr))
def main():
    check('audit');out=[]
    for t in plan['trials']:
        n=t['name'];folder=D/n
        if '--follow' in sys.argv:
            end=time.monotonic()+1800
            while not ((folder/'result.json').exists() and (D/(n+'_sync.json')).exists() and (R/'work'/(n+'_live_controller.yaml')).exists()):
                assert time.monotonic()<end,n
                time.sleep(8)
        if '--partial' in sys.argv and not (D/(n+'_sync.json')).exists():continue
        if not (folder/'selection_audit.json').exists() or '--recheck' in sys.argv:
            with (R/'work'/(n+'_audit.log')).open('w',encoding='utf8') as f:
                subprocess.run([sys.executable,'-X','utf8','-u','precision_audit.py',n],check=True,stdout=f,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
        x=noise_audit(t);out.append(x)
        (folder/'noise_audit.json').write_text(json.dumps(x,indent=2))
        s=load(folder/'selection_audit.json')['summary']
        print('VERIFIED',n,s['verdict'],round(s['position_error_m'],4),round(s['min_proxy_euclidean_gap_m'],4),round(x['xy_rmse_cm'],2),flush=True)
    if len(out)==len(plan['trials']):save('noise.csv',out)
if __name__=='__main__':main()
