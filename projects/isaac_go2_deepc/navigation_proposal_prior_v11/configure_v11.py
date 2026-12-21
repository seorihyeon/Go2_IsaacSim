"""One-time scoped migration from preserved v10 sources."""
from pathlib import Path
import json
R=Path(__file__).resolve().parent
def edit(name,old,new):
    p=R/name;s=p.read_text();assert s.count(old)==1,(name,old[:70],s.count(old));p.write_text(s.replace(old,new),encoding='utf-8',newline='\n')
p=R/'controller_contract.json';c=json.loads(p.read_text());c.pop('methods',None);c['modes']={
    'original':dict(raw_id=0,body_id=0,score_policy=0),
    'command':dict(raw_id=1,body_id=1,score_policy=0),
    'identified':dict(raw_id=2,body_id=2,score_policy=0),
    'prior':dict(raw_id=3,body_id=2,score_policy=1)}
c['score_policy_names']=['legacy_gaussian_cross','finite_slot_prior_critic_only'];p.write_text(json.dumps(c,indent=2),encoding='utf-8')
edit('control.py',"import math\nMODES=['original','command','identified']","import math,json\nfrom pathlib import Path\n_CONTRACT=json.loads((Path(__file__).resolve().parent/'controller_contract.json').read_text())\nMODE_IDS={name:value['raw_id'] for name,value in _CONTRACT['modes'].items()}\nMODES=list(MODE_IDS)")
edit('pipeline.py','from control import MODES','from control import MODES,MODE_IDS')
edit('pipeline.py','MODES.index(args.mode)','MODE_IDS[args.mode]')
edit('pipeline.py',"NAME='isaac-go2-command-v10'","NAME='isaac-go2-prior-v11'")
p=R/'pipeline.py';p.write_text(p.read_text().replace('isaac-go2-command:v10','isaac-go2-prior:v11'),encoding='utf-8')
(R/'settings.py').write_text('BRIDGE_PORT=8888\nROS_DOMAIN_ID=84\n')
edit('Dockerfile','FROM isaac-go2-sync:v8','FROM isaac-go2-command:v10')
edit('sync_gate.hpp','#include "contract_generated.hpp"','#include "contract_generated.hpp"\n#include "proposal_score.hpp"')
edit('sync_gate.hpp','inline int method(){const char* p=std::getenv("GO2_SELECT_MODE");return p?std::atoi(p):0;}','inline int raw_method(){const char* p=std::getenv("GO2_SELECT_MODE");return p?std::atoi(p):0;}\ninline int method(){return go2_score::body_method(raw_method());}')
edit('instrumented/optimizer.cpp','  auto bounded_noises_vx = state_.cvx - control_sequence_.vx;','  const xt::xtensor<float,1> critic_base=costs_; // deep copy, never an expression alias\n  auto bounded_noises_vx = state_.cvx - control_sequence_.vx;')
edit('instrumented/optimizer.cpp','  go2_trace::sink.one("total_cost",costs_);','''  go2_trace::sink.one("legacy_total_cost",costs_);
  const xt::xtensor<float,1> legacy_cross=costs_-critic_base;
  go2_trace::sink.one("legacy_cross_score",legacy_cross);
  const int raw_mode=go2_sync::raw_method();
  go2_score::apply(costs_,critic_base,raw_mode);
  go2_trace::sink.values("score_policy",{static_cast<float>(raw_mode),static_cast<float>(go2_score::body_method(raw_mode)),static_cast<float>(go2_score::policy(raw_mode)),1.f/static_cast<float>(settings_.batch_size)});
  go2_trace::sink.one("total_cost",costs_);''')
print('V11_MIGRATED')
