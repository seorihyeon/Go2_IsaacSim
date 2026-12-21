from pathlib import Path
import subprocess,json
R=Path(__file__).resolve().parent;D=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
out=[]
for name in ['correct','all_finite','reverse_order']:
    folder=R/'work'/('cost_float_'+name);folder.mkdir()
    header=(R/'candidate_policy.hpp').read_text()
    if name=='all_finite':header=header.replace('(bits & UINT64_C(0x7ff0000000000000))!=UINT64_C(0x7ff0000000000000)','true')
    if name=='reverse_order':header=header.replace('return ca<cb','return ca>cb')
    (folder/'candidate_policy.hpp').write_text(header,encoding='utf-8');(folder/'check_candidate_policy.cpp').write_bytes((R/'check_candidate_policy.cpp').read_bytes())
    result=subprocess.run([D,'run','--rm','-v',str(folder)+':/test:ro','isaac-go2-prior:v11','bash','-lc','ulimit -c 0; g++ -O3 -ffast-math -mno-avx512f -msse4.2 -mavx2 -mfma -ffp-contract=fast -mtune=generic -std=c++17 -I/test /test/check_candidate_policy.cpp -o /tmp/check && /tmp/check'],capture_output=True,text=True,creationflags=subprocess.CREATE_NO_WINDOW)
    assert (result.returncode==0) if name=='correct' else (result.returncode!=0 and 'Assertion' in result.stderr),(name,result.stdout,result.stderr)
    out.append(dict(name=name,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr));print('FAST_MATH_CHECK',name,result.returncode,flush=True)
(R/'evidence/fast_math_mutations.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
