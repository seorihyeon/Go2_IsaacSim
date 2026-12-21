"""Predeclared first-stall branches; no selection by replay success."""
from pathlib import Path
import csv,json
from trace_io import read,seq,candidates,np
from control import shape
HERE=Path(__file__).resolve().parent
def main():
    jobs=[];skipped=[]
    for t in json.loads((HERE/'protocol.json').read_text())['trials']:
        if t['label']!='diag1':continue
        name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";folder=HERE/'results'/name
        selection=json.loads((folder/'command_row_selection.json').read_text());selected=selection['selected_branch']
        if selected is None:skipped.append(dict(source=name,reason='No uniquely matched eligible stall/prefix under frozen selection'));continue
        r=selected['applied_row'];index=r['row_index'];frame=read(HERE/selected['file']);offset=int(selected['metadata']['shift'])
        rows=list(csv.DictReader((folder/'trace.csv').open()))
        assert index+10<len(rows)
        actual=np.array([[float(q['applied_'+axis]) for axis in ['vx','vy','wz']] for q in rows[index+1:index+11]])
        values=dict(actual=actual,mean=seq(frame['arrays'],'filtered')[offset:offset+10],
                    candidate=candidates(frame['arrays'])[selected['selected_candidate'],offset:offset+10])
        prefix=[[float(q['applied_'+axis]) for axis in ['vx','vy','wz']] for q in rows[:index+1]]
        for arm,commands in values.items():
            applied=np.array([shape(u.tolist(),t['mode']) for u in commands])
            changes=float(np.max(abs(applied-commands)))
            if arm=='candidate':assert changes<1e-6,'Selected original candidate required a projection'
            label=name+'_'+arm;spec=HERE/'results'/('branch_spec_'+label+'.json')
            spec.write_text(json.dumps(dict(source=name,arm=arm,mode=t['mode'],mission=t['mission'],
                cycle_id=selected['cycle_id'],candidate_id=selected['selected_candidate'],row_index=index,
                source_frame=selected['file'],prefix=prefix,commands=applied.tolist(),unshaped_commands=commands.tolist(),
                max_shaping_change=changes,initial_command_is_at_executed_offset=offset),indent=2)+'\n',encoding='utf-8')
            jobs.append(dict(name=label,spec=spec.relative_to(HERE).as_posix(),mode=t['mode'],mission=t['mission']))
    (HERE/'results/branch_jobs.json').write_text(json.dumps(dict(jobs=jobs,skipped=skipped),indent=2)+'\n',encoding='utf-8')
    print('PREDECLARED_BRANCH_JOBS',len(jobs),'SKIPPED',skipped)
if __name__=='__main__':main()
