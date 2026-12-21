"""Compile boundary examples; deliberately wrong rules must fail their asserts."""
import json,subprocess,shutil
from pathlib import Path
HERE=Path(__file__).resolve().parent
DOCKER=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
root=HERE/'work'/'mutation_checks';root.mkdir(exist_ok=True)
source=(HERE/'selection_core.hpp').read_text();test=(HERE/'check_selection_core.cpp').read_text()
# Last case distinguishes a wrong first-input comparison to u[0] instead of
# the actually applied input: u[0]=-.12, u[1]=-.12, prior applied=0 => invalid.
test=test.replace('  std::cout', '  assert(!feasible({U{-.12,0,0},U{-.12,0,0}},{0,0,0},l,1));\n  std::cout')
mutations={
    'correct':source,
    'ignore_valid_mask':source.replace('if(valid[i]&&std::isfinite(costs[i]))','if(std::isfinite(costs[i]))'),
    'global_min_softmax':source.replace('  double sum=0.;','  best=*std::min_element(costs.begin(),costs.end());\n  double sum=0.;'),
    'wrong_first_rate':source.replace('  for(std::size_t j=offset;j<sequence.size();++j){','  previous=sequence[0];\n  for(std::size_t j=offset;j<sequence.size();++j){'),
    'wrong_output_offset':source.replace('for(std::size_t j=offset;j<sequence.size();++j)', 'for(std::size_t j=offset+1;j<sequence.size();++j)')}
out={}
for name,header in mutations.items():
    folder=root/name;folder.mkdir(exist_ok=True);(folder/'selection_core.hpp').write_text(header);(folder/'test.cpp').write_text(test)
    script=f'g++ -O2 -std=c++17 /workspace/work/mutation_checks/{name}/test.cpp -o /tmp/test && /tmp/test'
    result=subprocess.run([DOCKER,'run','--rm','-v',str(HERE)+':/workspace','isaac-go2-sync:v8','bash','-lc',script],capture_output=True,text=True,creationflags=subprocess.CREATE_NO_WINDOW)
    out[name]=dict(exit_code=result.returncode,stdout=result.stdout,stderr=result.stderr)
    assert (result.returncode==0)==(name=='correct'),(name,result)
(root/'summary.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
print('CORRECT_PASS_FOUR_WRONG_RULES_REJECTED')
