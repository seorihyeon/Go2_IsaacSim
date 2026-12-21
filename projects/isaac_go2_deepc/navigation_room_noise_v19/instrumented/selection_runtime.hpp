#pragma once
#include "selection_core.hpp"
#include "candidate_policy.hpp"
#include "command_core.hpp"
#include "sync_gate.hpp"
#include "trace_sink.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace go2_select {
inline bool freePose(nav2_costmap_2d::Costmap2D* map,double x,double y,double yaw){
  const auto& b=go2_contract::footprint;const double c=std::cos(yaw),s=std::sin(yaw);
  const double cx=x+c*(b[0]+b[1])/2-s*(b[2]+b[3])/2,cy=y+s*(b[0]+b[1])/2+c*(b[2]+b[3])/2;
  const double hx=(b[1]-b[0])/2,hy=(b[3]-b[2])/2,h=map->getResolution()/2;
  const double ex=hx*std::abs(c)+hy*std::abs(s),ey=hx*std::abs(s)+hy*std::abs(c);
  unsigned int ix0,iy0,ix1,iy1;
  if(!map->worldToMap(cx-ex,cy-ey,ix0,iy0)||!map->worldToMap(cx+ex,cy+ey,ix1,iy1))return false;
  for(unsigned int iy=iy0;iy<=iy1;++iy)for(unsigned int ix=ix0;ix<=ix1;++ix){
    if(map->getCost(ix,iy)<254)continue;
    double wx,wy;map->mapToWorld(ix,iy,wx,wy);const double dx=wx-cx,dy=wy-cy;
    // Exact SAT overlap between the padded body rectangle and occupied cell.
    if(std::abs(dx)<=ex+h && std::abs(dy)<=ey+h &&
       std::abs(c*dx+s*dy)<=hx+h*(std::abs(c)+std::abs(s)) &&
       std::abs(-s*dx+c*dy)<=hy+h*(std::abs(c)+std::abs(s)))return false;
  }return true;
}

template<class Sequence>std::vector<U> vectorOf(const Sequence& sequence){
  std::vector<U> u(sequence.vx.shape(0));for(std::size_t j=0;j<u.size();++j)u[j]={sequence.vx(j),sequence.vy(j),sequence.wz(j)};return u;
}
template<class Sequence>void setSequence(Sequence& sequence,const std::vector<U>& u){
  for(std::size_t j=0;j<u.size();++j){sequence.vx(j)=u[j][0];sequence.vy(j)=u[j][1];sequence.wz(j)=u[j][2];}
}
inline std::vector<std::array<double,3>> rollout(const std::vector<U>& u,go2_command::History history,const U& measured,
    double x,double y,double yaw,const Limits& l,std::size_t offset,int method,int model_policy=0){
  std::vector<std::array<double,3>> result;go2_command::Pose p{x,y,yaw};U v=measured;go2_command::Predictor predictor(history,method,model_policy);
  for(std::size_t j=0;j<u.size();++j){const auto& cmd=u[std::min(j+offset,u.size()-1)];
    if(method==0){
      for(int a=0;a<3;++a)v[a]=std::clamp(cmd[a],v[a]-l.delta[a],v[a]+l.delta[a]);
      const double c=std::cos(p.yaw),s=std::sin(p.yaw);p.x+=.1*(c*v[0]-s*v[1]);p.y+=.1*(s*v[0]+c*v[1]);p.yaw+=.1*v[2];
    }else{const auto body=predictor.next(history,cmd,method,l,model_policy);go2_command::integrate(p,body);}
    result.push_back({p.x,p.y,p.yaw});
  }return result;
}
inline bool freeTrajectory(const std::vector<std::array<double,3>>& path,nav2_costmap_2d::Costmap2D* map){
  for(const auto& p:path)if(!freePose(map,p[0],p[1],p[2]))return false;return true;
}
template<class State,class Costs,class Sequence,class History,class Settings>
void select(State& state,const Costs& costs,Sequence& sequence,const History& history,const Settings& settings,
            nav2_costmap_2d::Costmap2D* map,bool critic_failed){
  const auto& obs=go2_sync::current;const int method=go2_sync::method();const std::size_t offset=settings.shift_control_sequence?1:0;
  Limits limits{{settings.constraints.vx_min,-settings.constraints.vy,-settings.constraints.wz},
                {settings.constraints.vx_max,settings.constraints.vy,settings.constraints.wz},
                {settings.model_dt*settings.constraints.ax_max,settings.model_dt*settings.constraints.ay_max,settings.model_dt*settings.constraints.az_max},go2_contract::planar_norm};
  const U measured{state.speed.linear.x,state.speed.linear.y,state.speed.angular.z};
  const double x=state.pose.pose.position.x,y=state.pose.pose.position.y,yaw=tf2::getYaw(state.pose.pose.orientation);
  xt::xtensor<float,2> grid=xt::zeros<float>({static_cast<std::size_t>(map->getSizeInCellsY()),static_cast<std::size_t>(map->getSizeInCellsX())});
  for(unsigned int iy=0;iy<map->getSizeInCellsY();++iy)for(unsigned int ix=0;ix<map->getSizeInCellsX();++ix)grid(iy,ix)=map->getCost(ix,iy);
  go2_trace::sink.two("costmap",grid);
  const float ox=map->getOriginX(),oy=map->getOriginY(),resolution=map->getResolution();
  go2_trace::sink.values("map_geometry",{ox,static_cast<float>(map->getOriginX()-ox),oy,static_cast<float>(map->getOriginY()-oy),resolution,static_cast<float>(map->getResolution()-resolution)});
  const std::size_t n=state.cvx.shape(0),h=state.cvx.shape(1);xt::xtensor<float,1> mask=xt::zeros<float>({n});std::size_t input_count=0;
  for(std::size_t i=0;i<n;++i){std::vector<U> u(h);for(std::size_t j=0;j<h;++j)u[j]={state.cvx(i,j),state.cvy(i,j),state.cwz(i,j)};if(feasible(u,obs.applied,limits,offset)){mask(i)=1;++input_count;}}
  go2_trace::sink.one("input_mask",mask);
  const int raw=go2_sync::raw_method(),model=go2_score::model_policy(raw);int selected=-1;std::size_t checked=0;
  if(go2_score::selection_policy(raw)==1){
    const auto order=cost_order(costs,n);
    if(!critic_failed && freePose(map,x,y,yaw))for(auto i:order){
      if(mask(i)==0 || !finite_cost(static_cast<double>(costs(i))))continue;
      std::vector<U> candidate(h);for(std::size_t j=0;j<h;++j)candidate[j]={state.cvx(i,j),state.cvy(i,j),state.cwz(i,j)};
      ++checked;if(freeTrajectory(rollout(candidate,obs.history,measured,x,y,yaw,limits,offset,method,model),map)){setSequence(sequence,candidate);selected=static_cast<int>(i);break;}
    }
    if(selected<0)setSequence(sequence,std::vector<U>(h,U{}));
  }else{auto copied_history=history;mppi::utils::savitskyGolayFilter(sequence,copied_history,settings);}
  go2_trace::sink.values("candidate_selection",{static_cast<float>(selected),static_cast<float>(checked),static_cast<float>(go2_score::selection_policy(raw))});
  go2_trace::sink.sequence("post_sg",sequence);
  const auto before=vectorOf(sequence);auto output=project(before,obs.applied,limits,offset);double change=0;
  for(std::size_t j=0;j<h;++j)for(int a=0;a<3;++a)change=std::max(change,std::abs(output[j][a]-before[j][a]));
  setSequence(sequence,output);go2_trace::sink.sequence("projected",sequence);
  auto path=rollout(output,obs.history,measured,x,y,yaw,limits,offset,method,model);
  auto other=rollout(output,obs.history,measured,x,y,yaw,limits,offset,method==2?1:2);
  auto dump=[&](const char* name,const auto& tr){xt::xtensor<float,2> a=xt::zeros<float>({tr.size(),std::size_t(3)});for(std::size_t j=0;j<tr.size();++j)for(int k=0;k<3;++k)a(j,k)=tr[j][k];go2_trace::sink.two(name,a);};
  dump("returned_plan",path);dump("returned_plan_other_model",other);
  const bool valid=freePose(map,x,y,yaw)&&freeTrajectory(path,map),shadow=freePose(map,x,y,yaw)&&freeTrajectory(other,map);
  int status=critic_failed?5:((go2_score::selection_policy(raw)==1 && selected<0)?6:(!valid?4:0));if(status)output.assign(h,U{});
  go2_trace::sink.values("selection",{static_cast<float>(method),static_cast<float>(input_count),static_cast<float>(status),static_cast<float>(change),static_cast<float>(valid),static_cast<float>(shadow)});
  setSequence(sequence,output);go2_sync::output_status=status;
}
}
