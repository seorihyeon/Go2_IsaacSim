from pathlib import Path
import subprocess,shutil,json
R=Path(__file__).resolve().parent;D=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe';out=[]
mutations={'prior_retains_cross':('proposal_score.hpp','if(policy(raw)==1)','if(false)'),
 'legacy_loses_cross':('proposal_score.hpp','if(policy(raw)==1)','if(true)'),
 'prior_uses_follower':('score_contract.hpp','{0,1,2,2}','{0,1,2,1}')}
for name,mutation in [('correct',None),*mutations.items()]:
    folder=R/'work/score_mutations'/name;folder.mkdir(parents=True,exist_ok=False)
    for f in ['check_score.cpp','proposal_score.hpp','score_contract.hpp']:shutil.copy2(R/f,folder/f)
    if mutation:
        p=folder/mutation[0];s=p.read_text();assert mutation[1] in s;p.write_text(s.replace(mutation[1],mutation[2]))
    command=[D,'run','--rm','-v',f'{folder}:/test','isaac-go2-command:v10','bash','-lc','ulimit -c 0; g++ -O3 -std=c++17 -I/test /test/check_score.cpp -o /tmp/test && /tmp/test']
    result=subprocess.run(command,capture_output=True,text=True,creationflags=subprocess.CREATE_NO_WINDOW);assert (result.returncode==0) if mutation is None else (result.returncode!=0 and 'terminate called' in result.stderr),(name,result.stderr)
    out.append(dict(name=name,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr));print('SCORE_MUTATION',name,result.returncode,flush=True)
(R/'evidence/score_mutations.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
