"""Paired analysis. Reference is frozen v18, not a new ideal run."""
from room_results import R,D,load,save,plan,read_rows,csv,sha,math,np,json,GOAL
from tracks import clearance
from audit_trials import REFERENCE
from statistics import mean,median,stdev
def records(path):
    with path.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def keyed(path):return {r['name']:r for r in records(path)}
def integer(r,k):return int(r[k]=='True')
def trial(base,row,track,measured):
    n=row['name'];f=base/n;r=read_rows(f/'trace.csv');phys=read_rows(f/'physics_trace.csv')
    result=load(f/'result.json');s=load(f/'selection_audit.json')['summary']
    t0=result['goal_time'];final=phys[-1];cm=100*math.dist([final['x'],final['y']],GOAL)
    assert abs(cm-100*float(row['error_m']))<1.e-7
    assert len(phys)==int(row['phys'])==s['physics_samples']
    g,obj=clearance(phys,load(f/'scene_geometry.json'));i=int(g.argmin())
    assert abs(g[i]-float(row['gap_m']))<1e-7 and abs(g[i]-track['nearest']['gap_m'])<1e-7
    assert track['nearest']['object']==obj[i] and abs(phys[i]['t']-t0-track['nearest']['t_s'])<1e-6
    success=integer(row,'operational_success')
    check=bool(s['arrival_with_original_stopping_definition'] and s['strict_stopping_pass'] is True)
    assert success==check and integer(row,'strict25')==int(check and cm<=25)
    stop=next((v for v in r if v['sync_kind']=='fresh' and v['sync_status']==1),None)
    idx=max((k for k,x in enumerate(phys) if any(x['applied_'+q]!=0 for q in ('vx','vy','wz'))),default=0)
    x0,y0=phys[idx]['x'],phys[idx]['y']
    motion=[100*math.hypot(q['x']-x0,q['y']-y0) for q in phys[idx:]]
    zt=motion.index(max(motion))
    assert abs(max(motion)-float(row['stop_drift_m'])*100)<1e-6
    tail=[[k*.005,round(motion[k],4)] for k in sorted(set(list(range(0,len(motion),5))+[zt,len(motion)-1]))]
    violated=[k for k,v in enumerate(phys) if v['envelope_violation']]
    incident=None
    if violated:
        left,right,bottom,top=load(f/'scene_geometry.json')['safety_bounds']
        delta=[math.hypot(max(0.,left-q['body_xmin'],q['body_xmax']-right),max(0.,bottom-q['body_ymin'],q['body_ymax']-top)) for q in phys]
        incident=dict(t=round(phys[violated[0]]['t']-t0,3),last=round(phys[violated[-1]]['t']-t0,3),count=len(violated),
                      max_mm=max(delta)*1000,gap_cm=min(g[k] for k in violated)*100,lower_cm=min(g[k]-delta[k] for k in violated)*100)
    data=dict(name=n,within35=int(cm<=35),within25=int(cm<=25),zero_peak_s=zt*.005,zero_s=(len(motion)-1)*.005,
              first_over5_s=next((i*.005 for i,x in enumerate(motion) if x>5),None),source='noisy' if measured else 'ideal',kind=row['kind'],scenario=row['scenario'],seed=int(row['seed']),
              success=success,strict25=integer(row,'strict25'),status=row['status'],route=row['route'],direct=integer(row,'direct_gate'),
              gap_cm=100*float(g[i]),nearest=obj[i],at_s=track['nearest']['t_s'],final_cm=cm,
              nav_success=int(r[-1]['state']=='succeeded'),seconds=float(row['seconds']),path_m=float(row['path_m']),
              max_zero_movement_cm=float(row['stop_drift_m'])*100,overlaps=int(row['overlaps']),falls=int(row['falls']),
              envelope=int(row['envelope']),replans=int(row['replans']),confirmed=int(row['confirmed']),
              forward_s=float(row['forward_s']),reverse_s=float(row['reverse_s']),
              normal_rate=int(row['rate']),terminal_steps=int(row['stop_exceptions']),phys=len(phys),frames=int(row['frames']),
              trigger_s=None,indicated_cm=None,true_trigger_cm=None,drift_cm=None,trigger_error_cm=None,localization_cm=None)
    if stop:
        indicated=100*stop['active_goal_distance'];real=100*stop['goal_distance']
        local=100*math.hypot(stop['x']-stop['est_x'],stop['y']-stop['est_y']) if measured else 0.
        data.update(trigger_s=round(stop['t']-t0,2),indicated_cm=indicated,true_trigger_cm=real,drift_cm=cm-real,
                    trigger_error_cm=real-indicated,localization_cm=local)
    est=[[round(v['t']-t0,2),*[round(v[k],5) for k in ['est_x','est_y','est_yaw','active_goal_distance']]] for v in r if v['t']>=t0] if measured else []
    return data,dict(summary=data,incident=incident,zero=tail,track=track['samples'],est=est,replans=track['replans'])
def summarize(rows,matched):
    def series(k):return [x[k] for x in rows]
    out={k:sum(series(k)) for k in ['success','within35','within25','strict25','overlaps','falls','envelope','nav_success','replans','confirmed','phys','frames','normal_rate','terminal_steps']}
    out['n']=len(rows);out['matched_n']=sum(r['name'] in matched for r in rows)
    for field in ['gap_cm','final_cm','max_zero_movement_cm','seconds','path_m']:
        a=[r[field] for r in rows if field=='gap_cm' or r['name'] in matched];out[field]=dict(mean=mean(a),median=median(a),sd=stdev(a),minimum=min(a),maximum=max(a))
    return out
def run():
    base=REFERENCE/'results';manifest=load(REFERENCE/'delivery_manifest.json')
    for f in ['trials.csv','closest.csv','tracks.json','summary.json']:
        assert sha(base/f)==manifest['results/'+f]
    refs=keyed(base/'trials.csv');new=keyed(D/'trials.csv')
    raw=[load(p/'tracks.json') for p in (base,D)]
    noise=keyed(D/'noise.csv')
    assert len(new)==len(refs)==len(noise)==7
    rows=[];diff=[];ui=[]
    for t in plan['trials']:
        n=t['name'];a=refs[n];b=new[n]
        assert a['first_bank']==b['first_bank'] and a['kind']==b['kind']==t['kind']
        for k in ('trace.csv','physics_trace.csv','result.json','selection_audit.json'):
            assert sha(base/n/k)==manifest[f'results/{n}/{k}']
        old,c=trial(base,a,raw[0][n],False);now,d=trial(D,b,raw[1][n],True)
        assert old['scenario']==now['scenario'] and old['seed']==now['seed']
        rows.extend([old,now])
        ui.append(dict(name=n,kind=t['kind'],scenario=t['scenario'],seed=t['seed'],ideal=c,noisy=d,noise=noise[n]))
        pair=dict(name=n,paired_arrival=old['nav_success']*now['nav_success'],kind=t['kind'],scenario=t['scenario'],seed=t['seed'])
        for k in ['success','strict25','gap_cm','final_cm','seconds','max_zero_movement_cm']:
            pair['ideal_'+k]=old[k];pair['noisy_'+k]=now[k];pair['change_'+k]=now[k]-old[k]
        diff.append(pair)
    matched={d['name'] for d in diff if d['paired_arrival']}
    summary={k:summarize([v for v in rows if v['kind']=='room' and v['source']==k],matched) for k in ['ideal','noisy']}
    normal=[x for x in diff if x['kind']=='room']
    for k in ('gap_cm','final_cm'):
        vals=[x['change_'+k] for x in normal if k=='gap_cm' or x['paired_arrival']]
        summary['change_'+k]=dict(mean=mean(vals),sd=stdev(vals),smaller=sum(v<0 for v in vals),larger=sum(v>0 for v in vals))
    save('paired.csv',diff);save('endpoint.csv',rows)
    (D/'comparison.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
    (D/'playback.json').write_text(json.dumps(ui,separators=(',',':'),allow_nan=False))
    for k in ('ideal','noisy'):print(k,summary[k]['success'],summary[k]['strict25'],summary[k]['gap_cm'],summary[k]['final_cm'])
if __name__=='__main__':run()
