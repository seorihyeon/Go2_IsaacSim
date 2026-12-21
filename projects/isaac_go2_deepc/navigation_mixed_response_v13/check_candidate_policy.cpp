#include "candidate_policy.hpp"
#include <array>
#include <cassert>
#include <iostream>
int main(){
  const double nan=std::numeric_limits<double>::quiet_NaN(),inf=std::numeric_limits<double>::infinity();
  const std::array<double,6> costs{nan,1.,1.,inf,-inf,0.};
  const auto order=go2_select::cost_order([&](std::size_t i){return costs[i];},costs.size());
  assert((order==std::vector<std::size_t>{5,1,2,0,3,4}));
  const std::array<float,6> float_costs{static_cast<float>(nan),1.f,1.f,static_cast<float>(inf),static_cast<float>(-inf),0.f};
  assert((go2_select::cost_order([&](std::size_t i){return float_costs[i];},float_costs.size())==std::vector<std::size_t>{5,1,2,0,3,4}));
  assert(go2_select::finite_cost(0.) && go2_select::finite_cost(-1.));
  assert(!go2_select::finite_cost(nan) && !go2_select::finite_cost(inf) && !go2_select::finite_cost(-inf));
  assert(go2_select::cost_order([&](std::size_t){return nan;},0).empty());
  std::cout<<"FINITE_STABLE_ORDER_FAST_MATH_PASS\n";
}
