#pragma once
namespace go2_score_contract {
inline constexpr int body_id[7]={0,1,2,2,2,2,2};
inline constexpr int score_policy[7]={0,0,0,1,1,1,1};
inline constexpr int model_policy[7]={0,0,0,0,1,1,1};
inline constexpr int sampler_policy[7]={0,0,0,0,0,1,1};
inline constexpr int selection_policy[7]={0,0,0,0,0,0,1};
inline constexpr int mode_count=7;
}
