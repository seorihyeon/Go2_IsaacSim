"""Auditable v13 runtime changes, with v11 source preserved externally."""
from pathlib import Path
import json,shutil
R=Path(__file__).resolve().parent
def edit(name,old,new,count=1):
    p=R/name;s=p.read_text();assert s.count(old)==count,(name,old,s.count(old));p.write_text(s.replace(old,new),encoding='utf-8')
c=json.loads((R/'controller_contract.json').read_text())
for v in c['modes'].values():v.update(model_policy=0,sampler_policy=0,selection_policy=0)
for name,raw,sampler,selection in [('refit',4,0,0),('structured',5,1,0),('best',6,1,1)]:
    c['modes'][name]=dict(raw_id=raw,body_id=2,score_policy=1,model_policy=1,sampler_policy=sampler,selection_policy=selection)
(R/'controller_contract.json').write_text(json.dumps(c,indent=2),encoding='utf-8')
edit('generate_score_contract.py',"['body_id','score_policy']","['body_id','score_policy','model_policy','sampler_policy','selection_policy']")
edit('proposal_score.hpp','// Fixed finite-bank problem:', '''inline int model_policy(int raw){validate(raw);return go2_score_contract::model_policy[raw];}
inline int sampler_policy(int raw){validate(raw);return go2_score_contract::sampler_policy[raw];}
inline int selection_policy(int raw){validate(raw);return go2_score_contract::selection_policy[raw];}
// Fixed finite-bank problem:''')
edit('command_core.hpp','#include "response_weights.hpp"','#include "response_weights.hpp"\n#include "response_weights_refit.hpp"')
edit('command_core.hpp','inline S infer(const History& h,const U& u){','inline S infer(const History& h,const U& u,int model_policy=0){\n'+''.join(f'  const double* {key}=model_policy?weights_refit::{key}:weights::{key};\n' for key in ['mean','scale','center','radius','uscale','w0','b0','w1','b1','w2','b2']))
p=R/'command_core.hpp';s=p.read_text();begin=s.index('  double x[57]');end=s.index('inline void append');body=s[begin:end]
for key in ['mean','scale','center','radius','uscale','w0','b0','w1','b1','w2','b2']:body=body.replace('weights::'+key,key)
s=s[:begin]+body+s[end:];p.write_text(s,encoding='utf-8')
edit('command_core.hpp','int method,const go2_select::Limits& l){','int method,const go2_select::Limits& l,int model_policy=0){')
edit('command_core.hpp','s=infer(h,u);','s=infer(h,u,model_policy);')
edit('command_core.hpp','const go2_select::Limits& l){\n  const std::size_t n=state.cvx.shape(0),h=state.cvx.shape(1);','const go2_select::Limits& l,int sampler_policy=0){\n  const std::size_t n=state.cvx.shape(0),h=state.cvx.shape(1);')
edit('command_core.hpp','template<class State,class Sequence>void propose', '''inline U structured_target(int i){
  static constexpr double targets[20][3]={{-.15,0,0},{-.145,0,0},{-.14,0,0},{-.13,0,0},{0,-.2,0},{0,.2,0},{-.15,-.2,0},{-.15,.2,0},{-.15,-.16,0},{-.15,.16,0},{.15,0,0},{.3,0,0},{.15,-.2,0},{.15,.2,0},{.3,-.2,0},{.3,.2,0},{0,0,-.7},{0,0,.7},{0,0,0},{.075,0,0}};
  const auto& t=targets[i%20];return {t[0],t[1],t[2]};
}
template<class State,class Sequence>void propose''')
edit('command_core.hpp','if(i<450)seq[j]=target(i);', '''if(sampler_policy && i<1000){const int holds[5]={6,12,18,24,29};seq[j]=j<=static_cast<std::size_t>(holds[(i/20)%5])?structured_target(i):U{};}
      else if(!sampler_policy && i<450)seq[j]=target(i);''')
edit('command_core.hpp','const go2_select::Limits& l,Pose origin){','const go2_select::Limits& l,Pose origin,int model_policy=0){')
edit('command_core.hpp','next(hist,u,method,l);','next(hist,u,method,l,model_policy);')
edit('instrumented/optimizer.cpp','go2_command::propose(state_,control_sequence_,go2_sync::current.applied,l);','go2_command::propose(state_,control_sequence_,go2_sync::current.applied,l,go2_score::sampler_policy(go2_sync::raw_method()));')
old='go2_command::predict(state_,generated_trajectories_,go2_sync::current.history,go2_sync::method(),l,{state_.pose.pose.position.x,state_.pose.pose.position.y,tf2::getYaw(state_.pose.pose.orientation)});'
edit('instrumented/optimizer.cpp',old,old[:-2]+',go2_score::model_policy(go2_sync::raw_method()));')
edit('instrumented/optimizer.cpp','  go2_trace::sink.one("total_cost",costs_);','  go2_trace::sink.values("model_contract",{static_cast<float>(go2_score::model_policy(raw_mode)),static_cast<float>(go2_score::sampler_policy(raw_mode)),static_cast<float>(go2_score::selection_policy(raw_mode))});\n  go2_trace::sink.one("total_cost",costs_);')
edit('selection_runtime.hpp','std::size_t offset,int method){','std::size_t offset,int method,int model_policy=0){')
edit('selection_runtime.hpp','go2_command::next(history,cmd,method,l);','go2_command::next(history,cmd,method,l,model_policy);')
edit('selection_runtime.hpp','void select(State& state,const Costs&,Sequence& sequence','void select(State& state,const Costs& costs,Sequence& sequence')
edit('selection_runtime.hpp','  auto copied_history=history;mppi::utils::savitskyGolayFilter(sequence,copied_history,settings);', '''  const int raw=go2_sync::raw_method(),model=go2_score::model_policy(raw);int selected=-1;std::size_t checked=0;
  if(go2_score::selection_policy(raw)==1){
    std::vector<std::size_t> order(n);for(std::size_t i=0;i<n;++i)order[i]=i;
    std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){const double ca=costs(a),cb=costs(b);if(!std::isfinite(ca))return false;if(!std::isfinite(cb))return true;return ca<cb;});
    if(!critic_failed && freePose(map,x,y,yaw))for(auto i:order){
      if(mask(i)==0 || !std::isfinite(static_cast<double>(costs(i))))continue;
      std::vector<U> candidate(h);for(std::size_t j=0;j<h;++j)candidate[j]={state.cvx(i,j),state.cvy(i,j),state.cwz(i,j)};
      ++checked;if(freeTrajectory(rollout(candidate,obs.history,measured,x,y,yaw,limits,offset,method,model),map)){setSequence(sequence,candidate);selected=static_cast<int>(i);break;}
    }
    if(selected<0)setSequence(sequence,std::vector<U>(h,U{}));
  }else{auto copied_history=history;mppi::utils::savitskyGolayFilter(sequence,copied_history,settings);}
  go2_trace::sink.values("candidate_selection",{static_cast<float>(selected),static_cast<float>(checked),static_cast<float>(go2_score::selection_policy(raw))});''')
edit('selection_runtime.hpp','offset,method);','offset,method,model);')
edit('selection_runtime.hpp','int status=critic_failed?5:(!valid?4:0);','int status=critic_failed?5:((go2_score::selection_policy(raw)==1 && selected<0)?6:(!valid?4:0));')
edit('response_numpy.py','def load():return {k:v','def load():return {k:v',count=0) if False else None
edit('response_numpy.py',"def load():return {k:np.array(v,float) for k,v in json.loads((R/'response_model.json').read_text()).items()}","def load(policy=0):return {k:np.array(v,float) for k,v in json.loads((R/('response_model.json' if policy else 'response_model_old.json')).read_text()).items()}")
edit('pipeline.py',"NAME='isaac-go2-prior-v11'","NAME='isaac-go2-mixed-v13'")
edit('pipeline.py','isaac-go2-prior:v11','isaac-go2-mixed:v13',count=2)
edit('Dockerfile','FROM isaac-go2-command:v10','FROM isaac-go2-prior:v11')
edit('export_model.py','namespace weights {','namespace weights_refit {')
edit('export_model.py',"R/'response_weights.hpp'","R/'response_weights_refit.hpp'")
for name in ['command_core.hpp','selection_runtime.hpp','proposal_score.hpp','score_contract.hpp']:
    if (R/name).exists():shutil.copy2(R/name,R/'instrumented'/name)
print('V13_CONFIGURED')
