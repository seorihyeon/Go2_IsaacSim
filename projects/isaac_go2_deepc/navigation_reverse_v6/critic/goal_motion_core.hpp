#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace go2_goal {
constexpr double pi=3.141592653589793;
inline double wrap(double x){return std::atan2(std::sin(x),std::cos(x));}
inline double square(double x){return x*x;}
struct Settings {
  double near_radius=1.2,release_radius=1.5,entry_angle=pi/4,release_angle=65*pi/180;
  double goal_tolerance=.25,back_speed=.15,forward_speed=.06,left_speed=.15,right_speed=.15;
  double reverse_weight=8.,response_weight=4.,max_cost=20.;
  bool prefer_reverse=true,response_target=true;
};
struct Mode {
  bool active=false,rear=false,blocked=false;
  double gx=0,gy=0,px=0,py=0,entry_yaw=0,goal_distance=0;
};
class GoalPolicy {
public:
  Settings settings;
  Mode update(double gx,double gy,double x,double y,double yaw,double time,double px,double py,bool has_path) {
    const double distance=std::hypot(gx-x,gy-y);
    if(!have_goal_ || std::hypot(gx-gx_,gy-gy_)>.001 || time<last_time_){
      have_goal_=true;gx_=gx;gy_=gy;rear_=false;blocked_=false;
      tracking_=false;best_anchor_=distance;progress_time_=time;
    }
    last_time_=time;
    Mode result;result.gx=gx;result.gy=gy;result.px=px;result.py=py;
    result.goal_distance=distance;result.blocked=blocked_;
    // Stop eligibility takes priority over entering a rear preference mode.
    if(distance<=settings.goal_tolerance || !has_path){rear_=false;return result;}
    const double c=std::cos(yaw),s=std::sin(yaw);
    const double dx=c*(gx-x)+s*(gy-y),dy=-s*(gx-x)+c*(gy-y);
    const double pathx=c*(px-x)+s*(py-y),pathy=-s*(px-x)+c*(py-y);
    const bool path_rear=pathx<0 && std::abs(std::atan2(pathy,-pathx))<=pi/3;
    const double angle=std::abs(std::atan2(dy,-dx));
    const bool eligible=dx<0 && path_rear && distance<=(rear_?settings.release_radius:settings.near_radius)
      && angle<=(rear_?settings.release_angle:settings.entry_angle);
    if(settings.prefer_reverse && eligible && !blocked_){
      if(!rear_)entry_yaw_=yaw;
      rear_=true;
    }else rear_=false;
    const bool active_zone=rear_ || distance<=settings.near_radius;
    if(!active_zone || (!rear_ && !settings.response_target)){return result;}
    if(!tracking_){tracking_=true;best_anchor_=distance;progress_time_=time;}
    // Monotonic record: oscillating back and forth cannot extend this timer.
    if(distance<=best_anchor_-.04){best_anchor_=distance;progress_time_=time;}
    if(time-progress_time_>=3.){blocked_=true;rear_=false;}
    result.blocked=blocked_;result.rear=rear_;result.entry_yaw=entry_yaw_;
    result.active=!blocked_ && (rear_ || settings.response_target);
    return result;
  }
  double cost(const Mode& mode,double x,double y,double yaw,double vx,double vy,double wz) const {
    if(!mode.active)return 0.;
    const bool stop=std::hypot(mode.gx-x,mode.gy-y)<=settings.goal_tolerance;
    double extra=0.;
    if(mode.rear){
      extra+=settings.reverse_weight*(square(std::max(vx,0.)/.30)+square(vy/.20)
        +square(wz/.25)+.25*square(wrap(yaw-mode.entry_yaw)/.4));
    }
    if(settings.response_target){
      double rx=0,ry=0;
      if(!stop){
        if(mode.rear)rx=-settings.back_speed;
        else{
          const double dx=std::cos(yaw)*(mode.px-x)+std::sin(yaw)*(mode.py-y);
          const double dy=-std::sin(yaw)*(mode.px-x)+std::cos(yaw)*(mode.py-y);
          if(std::abs(dx)>=std::abs(dy)){
            rx=dx<0?-settings.back_speed:settings.forward_speed;
            ry=std::abs(dx)>1e-9?rx*dy/dx:0.;
          }else{
            ry=dy<0?-settings.right_speed:settings.left_speed;
            rx=std::abs(dy)>1e-9?ry*dx/dy:0.;
          }
        }
      }
      // This is a command preference from measured pure-axis responses, not a
      // substituted learned dynamics model. No output velocity floor is used.
      if(stop){
        extra+=settings.response_weight*(square(vx/settings.back_speed)+square(vy/settings.left_speed));
      }else{
        const double norm=std::hypot(rx,ry);
        const double ux=rx/norm,uy=ry/norm;
        // Prefer at least the empirically moving command magnitude; already
        // effective faster progress is not pulled down to the minimum command.
        const double shortfall=std::max(0.,norm-(ux*vx+uy*vy))/norm;
        const double cross=(ux*vy-uy*vx)/settings.left_speed;
        extra+=settings.response_weight*(square(shortfall)+square(cross));
      }
    }
    return std::clamp(extra,0.,settings.max_cost);
  }
private:
  bool have_goal_=false,rear_=false,blocked_=false,tracking_=false;
  double gx_=0,gy_=0,last_time_=0,entry_yaw_=0,best_anchor_=0,progress_time_=0;
};
struct Pose {double x,y,yaw;};
struct Command {double vx,vy,wz;};
template<class PredictedPose,class CandidateCommand>
double trajectoryCost(const GoalPolicy& policy,const Mode& mode,Pose current,std::size_t steps,
                      PredictedPose predicted,CandidateCommand command){
  double sum=0,weight=0;
  for(std::size_t j=0;j<steps;++j){
    const Pose before=j?predicted(j-1):current;
    const Command u=command(j);
    const double w=1./(j+1);
    sum+=w*policy.cost(mode,before.x,before.y,before.yaw,u.vx,u.vy,u.wz);weight+=w;
  }
  return weight?sum/weight:0.;
}
}
