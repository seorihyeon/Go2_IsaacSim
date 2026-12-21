#include "goal_motion_core.hpp"
#include <cassert>
#include <iostream>
#include <vector>
using namespace go2_goal;
int main(){
  GoalPolicy policy;policy.settings.back_speed=.1;
  auto m=policy.update(-.9,0,0,0,0,0,-.35,0,true);
  assert(m.active && m.rear && !m.blocked);
  assert(policy.cost(m,0,0,0,-.1,0,0)==0.);
  assert(std::abs(policy.cost(m,0,0,0,0,0,0)-4.)<1e-12);
  assert(std::abs(policy.cost(m,0,0,0,-.02,0,0)-2.56)<1e-12);
  assert(policy.cost(m,0,0,0,.3,.2,.7)==20.);
  GoalPolicy rear_only;rear_only.settings.response_target=false;
  assert(!rear_only.update(-.9,0,0,0,0,0,.35,0,true).active);
  assert(rear_only.update(-.9,0,0,0,0,1,-.35,0,true).rear);
  GoalPolicy stopped;assert(!stopped.update(-.25,0,0,0,0,0,-.25,0,true).active);
  GoalPolicy progress;
  progress.update(-.9,0,0,0,0,0,-.35,0,true);
  progress.update(-.9,0,-.05,0,0,1,-.35,0,true);
  progress.update(-.9,0,0,0,0,2,-.35,0,true);
  progress.update(-.9,0,-.05,0,0,3,-.35,0,true);
  assert(progress.update(-.9,0,0,0,0,4,-.35,0,true).blocked);
  assert(!progress.update(-.95,0,0,0,0,4.1,-.35,0,true).blocked);
  for(double distance:{.251,.26}){
    GoalPolicy p;p.settings.back_speed=.1;
    auto mode=p.update(-distance,0,0,0,0,0,-distance,0,true);
    auto score=[&](double vx){
      std::vector<Pose> poses={{vx*.1,0,0},{vx*.1,0,0}};
      std::vector<Command> commands={{vx,0,0},{0,0,0}};
      return trajectoryCost(p,mode,{0,0,0},2,[&](size_t j){return poses[j];},[&](size_t j){return commands[j];});
    };
    assert(score(-.1)<score(-.02) && score(-.02)<score(0.));
    if(distance==.251){assert(std::abs(score(-.1))<1e-12);assert(std::abs(score(-.02)-2.56/1.5)<1e-12);}
  }
  GoalPolicy jitter;jitter.settings.response_target=false;
  jitter.update(-.9,0,0,0,0,0,-.35,0,true);
  jitter.update(-.9,0,0,0,0,2,-.15,.35,true);
  assert(jitter.update(-.9,0,0,0,0,4,-.35,0,true).blocked);
  GoalPolicy forward;auto fm=forward.update(.9,0,0,0,0,0,.35,0,true);
  assert(forward.cost(fm,0,0,0,.3,0,0)==0.);
  std::cout<<"CORE_GOAL_BOUNDARIES_PROGRESS_AND_COSTS_PASS\n";
}
