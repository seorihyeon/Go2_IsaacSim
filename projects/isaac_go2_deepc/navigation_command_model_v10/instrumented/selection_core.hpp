#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>
namespace go2_select {
using U=std::array<double,3>;
struct Limits {U lower,upper,delta;double norm;};
inline bool bounded(const U& u,const Limits& l){
  for(int a=0;a<3;++a)if(!std::isfinite(u[a]) || u[a]<l.lower[a]-1e-6 || u[a]>l.upper[a]+1e-6)return false;
  return std::hypot(u[0],u[1])<=l.norm+1e-6;
}
inline U amplitude(U u,const Limits& l){
  for(int a=0;a<3;++a)u[a]=std::clamp(u[a],l.lower[a],l.upper[a]);
  const double s=std::min(1.,l.norm/std::max(1e-20,std::hypot(u[0],u[1])));u[0]*=s;u[1]*=s;return u;
}
inline bool feasible(const std::vector<U>& sequence,U previous,const Limits& l,std::size_t offset){
  for(const auto& u:sequence)if(!bounded(u,l))return false;
  for(std::size_t j=offset;j<sequence.size();++j){
    for(int a=0;a<3;++a)if(std::abs(sequence[j][a]-previous[a])>l.delta[a]+1e-6)return false;
    previous=sequence[j];
  }return true;
}
inline std::vector<U> project(std::vector<U> sequence,U previous,const Limits& l,std::size_t offset){
  previous=amplitude(previous,l);
  for(std::size_t j=0;j<offset;++j)sequence[j]=amplitude(sequence[j],l);
  for(std::size_t j=offset;j<sequence.size();++j){
    U value=amplitude(sequence[j],l);
    for(int a=0;a<3;++a)value[a]=std::clamp(value[a],std::max(l.lower[a],previous[a]-l.delta[a]),std::min(l.upper[a],previous[a]+l.delta[a]));
    if(std::hypot(value[0],value[1])>l.norm){
      const double dx=value[0]-previous[0],dy=value[1]-previous[1];
      const double aa=dx*dx+dy*dy,bb=2*(previous[0]*dx+previous[1]*dy),cc=previous[0]*previous[0]+previous[1]*previous[1]-l.norm*l.norm;
      const double alpha=aa>1e-20?std::clamp((-bb+std::sqrt(std::max(0.,bb*bb-4*aa*cc)))/(2*aa),0.,1.):0.;
      value[0]=previous[0]+alpha*dx;value[1]=previous[1]+alpha*dy;
    }sequence[j]=value;previous=value;
  }return sequence;
}
struct Choice {std::vector<double> weights;int best=-1;std::size_t count=0;};
inline Choice choose(const std::vector<double>& costs,const std::vector<bool>& valid,double temperature){
  Choice result;result.weights.resize(costs.size(),0.);double best=std::numeric_limits<double>::infinity();
  for(std::size_t i=0;i<costs.size();++i)if(valid[i]&&std::isfinite(costs[i])){++result.count;if(costs[i]<best){best=costs[i];result.best=i;}}
  if(result.best<0)return result;
  double sum=0.;for(std::size_t i=0;i<costs.size();++i)if(valid[i]&&std::isfinite(costs[i]))sum+=(result.weights[i]=std::exp(-(costs[i]-best)/temperature));
  for(auto& weight:result.weights)weight/=sum;return result;
}
}
