#pragma once
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>
namespace go2_select {
// Integer exponent test remains valid under the inherited -ffast-math flags.
inline bool finite_cost(double value){
  static_assert(sizeof(double)==sizeof(std::uint64_t) && std::numeric_limits<double>::is_iec559);
  std::uint64_t bits;std::memcpy(&bits,&value,sizeof bits);return (bits & UINT64_C(0x7ff0000000000000))!=UINT64_C(0x7ff0000000000000);
}
template<class Costs>std::vector<std::size_t> cost_order(const Costs& costs,std::size_t n){
  std::vector<std::size_t> order(n);for(std::size_t i=0;i<n;++i)order[i]=i;
  std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){const double ca=costs(a),cb=costs(b);if(!finite_cost(ca))return false;if(!finite_cost(cb))return true;return ca<cb;});
  return order;
}
}
