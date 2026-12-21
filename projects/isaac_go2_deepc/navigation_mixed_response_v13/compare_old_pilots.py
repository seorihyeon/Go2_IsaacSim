"""Same seed isolated old/new runtime comparison; no edits to parent artifacts."""
from pathlib import Path
import json,csv
from trace_io import np,read
R=Path(__file__).resolve().parent;B=R/'evidence/baseline_native_v11';out=[]
for mode in ['original','prior']:
    name=f'pilot8850_{mode}_reverse_near_baseline';a=R/'results'/name;b=B/'results'/name
    rows=lambda p:list(csv.DictReader((p/'trace.csv').open(encoding='utf-8')))
    new,old=rows(a),rows(b);assert len(new)==len(old),(mode,len(new),len(old));errors={}
    for key in ['x','y','yaw','vx','vy','wz','applied_vx','applied_vy','applied_wz','command_vx','command_vy','command_wz']:
        error=max(abs(float(n[key])-float(o[key])) for n,o in zip(new,old));errors[key]=error;assert error<2e-4,(mode,key,error)
    files=lambda root:sorted((root/'results'/(name+'_optimizer')).glob('cycle_*.bin.gz'),key=lambda f:int(f.name.split('_')[1].split('.')[0]))
    nf,of=files(R),files(B);assert len(nf)==len(of);array_errors={};exact={}
    for n,o in zip(nf,of):
        an,ao=read(n)['arrays'],read(o)['arrays']
        for key in ['sampled_vx','sampled_vy','sampled_wz','candidate_vx','candidate_vy','candidate_wz','predicted_vx','predicted_vy','predicted_wz','critic_total','total_cost','returned_command']:
            e=float(np.max(abs(an[key].astype(float)-ao[key].astype(float))));array_errors[key]=max(array_errors.get(key,0.),e)
            exact[key]=exact.get(key,True) and memoryview(an[key]).tobytes()==memoryview(ao[key]).tobytes()
    assert all(v<2e-3 for v in array_errors.values()),(mode,array_errors)
    out.append(dict(mode=mode,rows=len(new),frames=len(nf),trace_max_abs_error=errors,array_max_abs_error=array_errors,array_float32_bytes_exact=exact,
                    new_status=json.loads((a/'result.json').read_text())['status'],old_status=json.loads((b/'result.json').read_text())['status']))
(R/'evidence/old_native_preservation.json').write_text(json.dumps(dict(passed=True,comparisons=out,scope='Fixed development seed8850; numerical parity,not a universal bitwise equivalence claim'),indent=2),encoding='utf-8')
print('OLD_NATIVE_BEHAVIOR_PRESERVED',[(r['mode'],max(r['trace_max_abs_error'].values()),max(r['array_max_abs_error'].values())) for r in out])
