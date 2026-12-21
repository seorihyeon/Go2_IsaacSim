from pathlib import Path
import subprocess,json,shutil
from response_numpy import np,load,rollout
R=Path(__file__).resolve().parent;V=R.parent/'navigation_command_model_v10';D=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
shutil.copy2(R.parent/'navigation_proposal_prior_v11'/'golden_vectors.hpp',R/'golden_vectors.hpp')
data=np.load(R/'evidence/model_golden.npz');values={key:data[key] for key in ['history','commands','prediction']};paths=[]
for h,u,y in zip(values['history'],values['commands'],values['prediction']):
    path,state=rollout(h,u,[0,0,0],2,load(1));np.testing.assert_allclose(state,y,atol=.0002,rtol=0);paths.append(path)
values['poses']=np.array(paths);header='#pragma once\nnamespace golden { inline constexpr int N='+str(len(paths))+';\n'
for k,v in values.items():header+='inline constexpr double '+k+'['+str(v.size)+']={'+','.join(format(float(x),'.10g') for x in v.ravel())+'};\n'
header+='}\n';(R/'golden_refit.hpp').write_text(header,encoding='utf-8')
base=(V/'check_command.cpp').read_text();extra='''
 State structured(2000,30);Seq center(30);propose(structured,center,{0,0,0},l,1);
 need(std::abs(structured.cvx(0,1)+.06)<1e-12&&std::abs(structured.cvx(0,6)+.15)<1e-12&&std::abs(structured.cvx(0,7)+.09)<1e-12&&std::abs(structured.cvx(0,9))<1e-12,"Structured hold6 then rate-limited stop");
 need(std::abs(structured.cvx(20,12)+.15)<1e-12&&std::abs(structured.cvx(20,13)+.09)<1e-12,"Structured hold12 ordering");
 for(int i=0;i<1000;++i)for(int j=0;j<30;++j)need(structured.cvx(i,j)==structured.cvx(i%100,j)&&structured.cvy(i,j)==structured.cvy(i%100,j)&&structured.cwz(i,j)==structured.cwz(i%100,j),"100 structured types repeated10 times");
'''
assert base.count(' double maxerr=0,poseerr=0;')==1;base=base.replace(' double maxerr=0,poseerr=0;',extra+' double maxerr=0,poseerr=0;')
out=[]
for name in ['old','refit','wrong_refit_model','wrong_hold']:
    folder=R/'work'/('model_check_'+name);folder.mkdir(exist_ok=True)
    for file in ['command_core.hpp','selection_core.hpp','response_weights.hpp','response_weights_refit.hpp','golden_vectors.hpp','golden_refit.hpp']:shutil.copy2(R/file,folder/file)
    code=base
    if name in ['refit','wrong_refit_model']:
        code=code.replace('#include "golden_vectors.hpp"','#include "golden_refit.hpp"')
        if name=='refit':code=code.replace('auto y=infer(hh,u);','auto y=infer(hh,u,1);')
    if name=='wrong_hold':
        p=folder/'command_core.hpp';s=p.read_text();assert '{6,12,18,24,29}' in s;p.write_text(s.replace('{6,12,18,24,29}','{7,12,18,24,29}'),encoding='utf-8')
    (folder/'check.cpp').write_text(code,encoding='utf-8')
    result=subprocess.run([D,'run','--rm','-v',str(folder)+':/test:ro','isaac-go2-mixed:v13','bash','-lc','ulimit -c 0; g++ -O3 -ffast-math -mavx2 -mfma -ffp-contract=fast -std=c++17 -I/test /test/check.cpp -o /tmp/check && /tmp/check'],capture_output=True,text=True,creationflags=subprocess.CREATE_NO_WINDOW)
    assert (result.returncode==0) if name in ['old','refit'] else (result.returncode!=0 and 'terminate called' in result.stderr),(name,result.stdout,result.stderr)
    out.append(dict(name=name,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr));print('MODEL_CHECK',name,result.returncode,flush=True)
(R/'evidence/model_build_checks.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
