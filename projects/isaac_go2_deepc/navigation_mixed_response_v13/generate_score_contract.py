from pathlib import Path
import json
R=Path(__file__).resolve().parent;c=json.loads((R/'controller_contract.json').read_text());m=sorted(c['modes'].values(),key=lambda x:x['raw_id']);assert [v['raw_id'] for v in m]==list(range(len(m)))
out='#pragma once\nnamespace go2_score_contract {\n'
for key in ['body_id','score_policy','model_policy','sampler_policy','selection_policy']:out+='inline constexpr int '+key+'['+str(len(m))+']={'+','.join(str(v[key]) for v in m)+'};\n'
out+='inline constexpr int mode_count='+str(len(m))+';\n}\n';(R/'score_contract.hpp').write_text(out,encoding='utf-8')
print('SCORE_CONTRACT_GENERATED')
