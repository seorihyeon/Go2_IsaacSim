"""Canonical row selection: never overwrite repeated uses of one callback.

The frozen collector/analyzer is retained as provenance. This separate stage
corrects its last-row convenience field using the unchanged raw callback log
and trace, before any physical branch outcomes are observed.
"""
from pathlib import Path
import csv,json,copy
from trace_io import np,AXES
HERE=Path(__file__).resolve().parent
def select(name):
    folder=HERE/'results'/name;analysis=json.loads((folder/'optimizer_analysis.json').read_text())
    with (folder/'trace.csv').open() as f:rows=list(csv.DictReader(f))
    frames={f['cycle_id']:f for f in analysis['frames_data']};by_event={}
    for event in analysis['command_matches']:
        if len(event['matching_cycles'])==1:
            cycle=event['matching_cycles'][0]
            if 'command_event_sequence' in frames[cycle] and frames[cycle]['command_event_sequence']==event['sequence']:
                by_event[event['sequence']]=frames[cycle]
    observed=[]
    for i,r in enumerate(rows):
        f=by_event.get(int(r['command_sequence']))
        if f is None or r['state']!='active' or np.max(abs(np.array(f['returned'])-[float(r['raw_'+axis]) for axis in AXES]))>1e-8:continue
        before=rows[max(0,i-9):i+1]
        stalled=len(before)==10 and all(q['state']=='active' and abs(float(q['vx']))<.015 and float(q['goal_distance'])>.26 for q in before)
        observed.append(dict(row_index=i,t=float(r['t']),cycle_id=f['cycle_id'],sequence=int(r['command_sequence']),
            observed_vx=float(r['vx']),goal_distance=float(r['goal_distance']),command=[float(r['command_'+axis]) for axis in AXES],
            stalled=stalled,command_pose_age_s=float(r['t'])-f['stamp_s']))
    eligible=[r for r in observed if r['stalled'] and frames[r['cycle_id']]['weighted'][0]>-.12 and frames[r['cycle_id']]['selected_candidate'] is not None]
    first=min(eligible,key=lambda r:r['t']) if eligible else None
    selected=copy.deepcopy(frames[first['cycle_id']]) if first else None
    if selected is not None:selected['applied_row']=first
    out=dict(directory=name,observed_rows=observed,selected_branch=selected,
             correction='Keep all row uses of the same command; choose first eligible row, not last overwritten convenience field',
             original_v1_selected_time=(analysis['selected_branch'] or {}).get('applied_row',{}).get('t'))
    (folder/'command_row_selection.json').write_text(json.dumps(out,indent=2)+'\n',encoding='utf-8')
    print('CANONICAL_FIRST_ROW',name,first and first['t']);return out
if __name__=='__main__':
    import sys;select(sys.argv[1])
