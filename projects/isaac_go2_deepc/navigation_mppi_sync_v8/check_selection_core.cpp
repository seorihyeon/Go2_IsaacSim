#include "selection_core.hpp"
#include <cassert>
#include <iostream>
int main(){
  using namespace go2_select;
  Limits l{{-.15,-.2,-.7},{.3,.2,.7},{.06,.04,.15},.3};
  // Invalid global minimum must not underflow all valid softmax weights.
  auto c=choose({-10000,10000,10001},{false,true,true},1.);
  assert(c.best==1&&c.count==2&&c.weights[0]==0.);
  assert(std::abs(c.weights[1]-1/(1+std::exp(-1.)))<1e-14);
  assert(choose({0.,1.},{false,false},.1).best==-1);
  assert(choose({5.,1.,1.},{true,true,true},.1).best==1);
  std::vector<U> legal{{-.06,0.,0.},{-.06,0.,0.},{-.12,0.,0.}};
  assert(feasible(legal,{0,0,0},l,1));
  auto bad=legal;bad[1][0]=-.1201;assert(!feasible(bad,{0,0,0},l,1));
  bad=legal;bad[2]={.25,.2,0};assert(!bounded(bad[2],l));
  auto projected=project({U{.3,.2,.8},U{.3,.2,.8},U{.3,.2,.8}},{0,0,0},l,1);
  assert(std::abs(projected[1][0]-.06)<1e-14&&std::abs(projected[1][1]-.04)<1e-14&&std::abs(projected[1][2]-.15)<1e-14);
  assert(feasible(projected,{0,0,0},l,1));
  assert(feasible(project(legal,{0,0,0},l,1),{0,0,0},l,1));
  assert(std::abs(project(legal,{0,0,0},l,1)[1][0]+.06)<1e-14);
  std::cout<<"MASKED_SOFTMAX_ARGMIN_CAP_RATE_PROJECTION_PASS\n";
}
