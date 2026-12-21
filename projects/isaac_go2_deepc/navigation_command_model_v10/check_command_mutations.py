"""Deliberately break each causal contract; independent fixtures must reject it."""
import shutil,subprocess,json
from pathlib import Path
R=Path(__file__).resolve().parent;D=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe';out=[]
mutations={
    'offset0':('std::min(j+1,h-1)','std::min(j,h-1)'),
    'history_not_shifted':('h[j]=h[j+1]','h[j]=h[j]'),
    'commands_overwritten':('state.cvx(i,j)=seq[j][0]','state.cvx(i,j)=0'),
    'wrong_end_heading':('p.yaw+=dt*s[2];const double c=std::cos(p.yaw),sn=std::sin(p.yaw);','const double c=std::cos(p.yaw),sn=std::sin(p.yaw);p.yaw+=dt*s[2];'),
    'gaussian_disabled':('if(i<450)seq[j]=target(i);','if(i<451)seq[j]=target(i);'),
    'raw_noise_replaced_with_body_velocity':('state.cvx(i,j)-nominal.vx(j)','state.vx(i,j)-nominal.vx(j)'),
}
for name,pair in [('correct',None),*mutations.items()]:
    folder=R/'work/mutations_expanded'/name;folder.mkdir(parents=True,exist_ok=False)
    for f in ['check_command.cpp','command_core.hpp','selection_core.hpp','response_weights.hpp','golden_vectors.hpp']:shutil.copy2(R/f,folder/f)
    if pair:
        p=folder/'command_core.hpp';s=p.read_text();assert pair[0] in s;p.write_text(s.replace(*pair))
    mount='/test';command=[D,'run','--rm','-v',f'{folder}:{mount}','isaac-go2-sync:v8','bash','-lc','ulimit -c 0; g++ -O3 -std=c++17 -I/test /test/check_command.cpp -o /tmp/check && /tmp/check']
    result=subprocess.run(command,capture_output=True,text=True,creationflags=subprocess.CREATE_NO_WINDOW)
    assert result.returncode==0 if pair is None else result.returncode!=0,(name,result.stdout,result.stderr)
    # A compile error is not an accepted mutation kill.
    if pair:assert 'terminate called' in result.stderr,(name,result.stderr)
    out.append(dict(name=name,returncode=result.returncode,output=result.stdout,stderr=result.stderr));print('MUTATION_CHECK',name,result.returncode,flush=True)
(R/'evidence/command_mutations.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
