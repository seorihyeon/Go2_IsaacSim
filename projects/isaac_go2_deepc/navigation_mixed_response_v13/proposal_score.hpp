#pragma once
#include <stdexcept>
#include "score_contract.hpp"
namespace go2_score {
inline void validate(int raw){if(raw<0||raw>=go2_score_contract::mode_count)throw std::invalid_argument("Unknown controller mode");}
inline int body_method(int raw){validate(raw);return go2_score_contract::body_id[raw];}
inline int policy(int raw){validate(raw);return go2_score_contract::score_policy[raw];}
inline int model_policy(int raw){validate(raw);return go2_score_contract::model_policy[raw];}
inline int sampler_policy(int raw){validate(raw);return go2_score_contract::sampler_policy[raw];}
inline int selection_policy(int raw){validate(raw);return go2_score_contract::selection_policy[raw];}
// Fixed finite-bank problem: min_w sum(w_i J_i)+T KL(w||uniform slots).
// Uniform prior => critic-only Gibbs. No continuous mixed/projection density claim.
template<class Tensor>void apply(Tensor& total,const Tensor& critic_base,int raw){
  if(policy(raw)==1)total=critic_base;
}
}
