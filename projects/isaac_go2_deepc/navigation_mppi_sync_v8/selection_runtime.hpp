#pragma once
#include "selection_core.hpp"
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
inline bool freeRollout(const std::vector<U>& u,const U& initial,double x,double y,double yaw,
                        const Limits& l,double dt,std::size_t offset,nav2_costmap_2d::Costmap2D* map){
  if(!freePose(map,x,y,yaw))return false;
  U v=initial;
  // Guard the command actually returned (offset 1) and its future suffix,
  // rather than the discarded u[0]. This is a discrete predictive guard.
  for(std::size_t j=offset;j<u.size();++j){
    for(int a=0;a<3;++a)v[a]=std::clamp(u[j][a],v[a]-l.delta[a],v[a]+l.delta[a]);
    const double c=std::cos(yaw),s=std::sin(yaw);x+=dt*(c*v[0]-s*v[1]);y+=dt*(s*v[0]+c*v[1]);yaw+=dt*v[2];
    if(!freePose(map,x,y,yaw))return false;
  }return true;
}
template<class Sequence>std::vector<U> vectorOf(const Sequence& sequence){
  std::vector<U> u(sequence.vx.shape(0));for(std::size_t j=0;j<u.size();++j)u[j]={sequence.vx(j),sequence.vy(j),sequence.wz(j)};return u;
}
template<class Sequence>void setSequence(Sequence& sequence,const std::vector<U>& u){
  for(std::size_t j=0;j<u.size();++j){sequence.vx(j)=u[j][0];sequence.vy(j)=u[j][1];sequence.wz(j)=u[j][2];}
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
  const std::size_t n=state.cvx.shape(0),h=state.cvx.shape(1);
  std::vector<bool> valid(n,false);std::vector<double> values(n);std::size_t input_count=0;
  std::vector<std::vector<U>> bank(n,std::vector<U>(h));
  for(std::size_t i=0;i<n;++i){
    values[i]=costs(i);for(std::size_t j=0;j<h;++j)bank[i][j]={state.cvx(i,j),state.cvy(i,j),state.cwz(i,j)};
    if(feasible(bank[i],obs.applied,limits,offset)){++input_count;valid[i]=freeRollout(bank[i],measured,x,y,yaw,limits,settings.model_dt,offset,map);}
  }
  const Choice choice=choose(values,valid,settings.temperature);
  xt::xtensor<float,1> mask=xt::zeros<float>({n}),weight=xt::zeros<float>({n});
  for(std::size_t i=0;i<n;++i){mask(i)=valid[i]?1:0;weight(i)=choice.weights[i];}
  go2_trace::sink.one("valid_mask",mask);go2_trace::sink.one("valid_weights",weight);
  auto original=sequence;auto copied_history=history;
  mppi::utils::savitskyGolayFilter(original,copied_history,settings);
  std::array<std::vector<U>,3> outputs;outputs[0]=vectorOf(original);outputs[1].assign(h,U{});outputs[2].assign(h,U{});
  if(choice.best>=0){
    outputs[2]=bank[choice.best];
    for(std::size_t i=0;i<n;++i)if(choice.weights[i]>0)for(std::size_t j=0;j<h;++j)for(int a=0;a<3;++a)outputs[1][j][a]+=choice.weights[i]*bank[i][j][a];
  }
  std::array<int,3> statuses{};std::array<double,3> changes{};
  for(int mode=0;mode<3;++mode){
    auto intermediate=sequence;setSequence(intermediate,outputs[mode]);go2_trace::sink.sequence("shadow_pre_"+std::to_string(mode),intermediate);
    if(critic_failed){statuses[mode]=5;outputs[mode].assign(h,U{});}
    else if(mode>0&&choice.best<0){statuses[mode]=2;outputs[mode].assign(h,U{});}
    else{
      auto projected=project(outputs[mode],obs.applied,limits,offset);
      for(std::size_t j=0;j<h;++j)for(int a=0;a<3;++a)changes[mode]=std::max(changes[mode],std::abs(projected[j][a]-outputs[mode][j][a]));
      if(mode>0&&changes[mode]>2e-6)throw std::runtime_error("Feasible selection changed by projection");
      outputs[mode]=std::move(projected);
      if(!freeRollout(outputs[mode],measured,x,y,yaw,limits,settings.model_dt,offset,map)){statuses[mode]=4;outputs[mode].assign(h,U{});}
    }
    auto final=sequence;setSequence(final,outputs[mode]);go2_trace::sink.sequence("shadow_final_"+std::to_string(mode),final);
  }
  go2_trace::sink.values("selection",{static_cast<float>(method),static_cast<float>(choice.best),static_cast<float>(input_count),static_cast<float>(choice.count),
    static_cast<float>(statuses[0]),static_cast<float>(statuses[1]),static_cast<float>(statuses[2]),
    static_cast<float>(changes[0]),static_cast<float>(changes[1]),static_cast<float>(changes[2])});
  setSequence(sequence,outputs[method]);go2_sync::output_status=statuses[method];
}
}
