"""Audit command call-site wiring independently of control.shape and own status."""
from pathlib import Path
import argparse,csv,gzip,json,math,statistics
from analyze import analyze

HERE=Path(__file__).resolve().parent

def verify(folder):
    out=analyze(folder)
    result=json.loads((folder/'result.json').read_text(encoding='utf-8'))
    rows=list(csv.DictReader((folder/'trace.csv').open()))
    mode=result['mode']
    for row in rows:
        # Independent scalar expected values: distinguishes a wrong caller mode
        # as well as a command shaper that silently drops the lateral axis.
        x=max(-.1,min(.3,float(row['raw_vx'])))
        y=max(-.2,min(.2,float(row['raw_vy']))) if mode=='mppi' else 0.
        w=float(row['raw_wz']);scale=min(1.,.7/abs(w)) if w else 1.
        x,y,w=x*scale,y*scale,w*scale
        length=math.sqrt(x*x+y*y)
        if mode=='mppi' and length>.3:x,y=x*.3/length,y*.3/length
        assert max(abs(float(row[k])-v) for k,v in zip(['command_vx','command_vy','command_wz'],[x,y,w]))<4e-8
    with gzip.open(HERE/'results'/(folder.name+'_costmaps.jsonl.gz'),'rt') as f:maps=[json.loads(x) for x in f]
    assert set(r['topic'] for r in maps)=={'/global_costmap/costmap','/local_costmap/costmap'}
    assert all(len(r['data'])==r['width']*r['height'] and abs(r['resolution']-.05)<1e-7 for r in maps)
    for label,prefix in [('requested','command'),('applied','applied'),('measured','')]:
        key=lambda axis:f'{prefix}_{axis}' if prefix else axis
        out[label+'_lateral_abs_distance_m']=sum(abs(float(r[key('vy')]))*.1 for r in rows)
        out[label+'_reverse_distance_m']=sum(max(0.,-float(r[key('vx')]))*.1 for r in rows)
        out[label+'_lateral_active_s']=sum(abs(float(r[key('vy')]))>.01 for r in rows)*.1
        out[label+'_reverse_active_s']=sum(float(r[key('vx')])<-.01 for r in rows)*.1
    out['costmap_snapshots']=len(maps)
    out['median_adapter_wait_wall_ms']=statistics.median(float(r['adapter_wait_wall_ms']) for r in rows)
    out['max_active_command_age_sim_s']=max([float(r['command_age_sim_s']) for r in rows if r['state']=='active'] or [0.])
    out['command_sequence_unchanged_steps']=sum(a['command_sequence']==b['command_sequence'] and b['state']=='active' for a,b in zip(rows,rows[1:]))
    (folder/'verification.json').write_text(json.dumps(out,indent=2)+'\n',encoding='utf-8')
    return out

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('name');args=parser.parse_args()
    print(json.dumps(verify(HERE/'results'/args.name),indent=2))
