#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <vector>
#include "selection_core.hpp"
#include "arx.hpp"
#include "imm.hpp"
#include <optional>
#include "response_weights.hpp"
#include "response_weights_refit.hpp"
namespace go2_command {
using U=go2_select::U;using S=std::array<double,6>;using Row=std::array<double,9>;using History=std::array<Row,6>;
inline S infer(const History& h,const U& u,int model_policy=0){
  const double* mean=model_policy?weights_refit::mean:weights::mean;
  const double* scale=model_policy?weights_refit::scale:weights::scale;
  const double* center=model_policy?weights_refit::center:weights::center;
  const double* radius=model_policy?weights_refit::radius:weights::radius;
  const double* uscale=model_policy?weights_refit::uscale:weights::uscale;
  const double* w0=model_policy?weights_refit::w0:weights::w0;
  const double* b0=model_policy?weights_refit::b0:weights::b0;
  const double* w1=model_policy?weights_refit::w1:weights::w1;
  const double* b1=model_policy?weights_refit::b1:weights::b1;
  const double* w2=model_policy?weights_refit::w2:weights::w2;
  const double* b2=model_policy?weights_refit::b2:weights::b2;

  double x[57],a[32],b[32];
  for(int j=0;j<6;++j){for(int k=0;k<6;++k)x[j*9+k]=(h[j][k]-mean[k])/scale[k];for(int k=0;k<3;++k)x[j*9+6+k]=h[j][6+k]/uscale[k];}
  for(int k=0;k<3;++k)x[54+k]=u[k]/uscale[k];
  if(model_policy && arx14::index()!=3)return arx14::eval(x,u,arx14::index());
  for(int j=0;j<32;++j){double z=b0[j];for(int k=0;k<57;++k)z+=w0[j*57+k]*x[k];a[j]=std::tanh(z);}
  for(int j=0;j<32;++j){double z=b1[j];for(int k=0;k<32;++k)z+=w1[j*32+k]*a[k];b[j]=std::tanh(z);}
  S out{};for(int j=0;j<6;++j){double z=b2[j];for(int k=0;k<32;++k)z+=w2[j*32+k]*b[k];out[j]=center[j]+radius[j]*std::tanh(z);}return out;
}
inline void append(History& h,const S& s,const U& u){for(int j=0;j<5;++j)h[j]=h[j+1];for(int k=0;k<6;++k)h[5][k]=s[k];for(int k=0;k<3;++k)h[5][6+k]=u[k];}
struct Predictor {
  std::optional<imm16::Filter> filter;
  Predictor(const History& h,int method,int policy){
    if(method==2 && policy && arx14::index()>=4)filter.emplace(h);
  }
  S next(History& h,const U& u,int method,const go2_select::Limits& l,int model_policy=0){
  S s{};
  if(filter){auto v=filter->step(u);return {v[0],v[1],v[2],0,0,0};}
  if(method==2)s=infer(h,u,model_policy);else{for(int k=0;k<6;++k)s[k]=h[5][k];for(int k=0;k<3;++k)s[k]=std::clamp(u[k],s[k]-l.delta[k],s[k]+l.delta[k]);}
  append(h,s,u);return s;
}
};
struct Pose{double x,y,yaw;};
inline void integrate(Pose& p,const S& s,double dt=.1){p.yaw+=dt*s[2];const double c=std::cos(p.yaw),sn=std::sin(p.yaw);p.x+=dt*(c*s[0]-sn*s[1]);p.y+=dt*(sn*s[0]+c*s[1]);}
inline U target(int i){const double xs[5]={-.15,-.075,0,.15,.30},ys[3]={-.20,0,.20},ws[3]={-.70,0,.70};i%=45;return {xs[i%5],ys[(i/5)%3],ws[(i/15)%3]};}
inline U structured_target(int i){
  static constexpr double targets[20][3]={{-.15,0,0},{-.145,0,0},{-.14,0,0},{-.13,0,0},{0,-.2,0},{0,.2,0},{-.15,-.2,0},{-.15,.2,0},{-.15,-.16,0},{-.15,.16,0},{.15,0,0},{.3,0,0},{.15,-.2,0},{.15,.2,0},{.3,-.2,0},{.3,.2,0},{0,0,-.7},{0,0,.7},{0,0,0},{.075,0,0}};
  const auto& t=targets[i%20];return {t[0],t[1],t[2]};
}
template<class State,class Sequence>void propose(State& state,const Sequence& nominal,const U& previous,const go2_select::Limits& l,int sampler_policy=0){
  const std::size_t n=state.cvx.shape(0),h=state.cvx.shape(1);
  for(std::size_t i=0;i<n;++i){
    std::vector<U> seq(h);seq[0]=previous;U e{};
    for(std::size_t j=1;j<h;++j){
      if(sampler_policy && i<1000){const int holds[5]={6,12,18,24,29};seq[j]=j<=static_cast<std::size_t>(holds[(i/20)%5])?structured_target(i):U{};}
      else if(!sampler_policy && i<450)seq[j]=target(i);
      else{const U raw={state.cvx(i,j)-nominal.vx(j),state.cvy(i,j)-nominal.vy(j),state.cwz(i,j)-nominal.wz(j)};
        for(int k=0;k<3;++k)e[k]=.9*e[k]+std::sqrt(.19)*raw[k];seq[j]={nominal.vx(j)+e[0],nominal.vy(j)+e[1],nominal.wz(j)+e[2]};}
    }
    seq=go2_select::project(std::move(seq),previous,l,1);
    for(std::size_t j=0;j<h;++j){state.cvx(i,j)=seq[j][0];state.cvy(i,j)=seq[j][1];state.cwz(i,j)=seq[j][2];}
  }
}
// 3 conditional-mode tracks per command sequence. The v16 mean path is
// retained only for matched guard checks and logging, never for branch cost.
struct ModeSample {float vx,vy,wz,x,y,yaw;};
struct Tracks {
  std::array<std::vector<ModeSample>,3> step;
  std::vector<std::array<double,3>> weight;
  void reset(std::size_t n,std::size_t h){
    weight.assign(n,{});for(auto& m:step)m.resize(n*h);
  }
  void save(const imm16::Filter& f,std::array<Pose,3>& poses,std::size_t i,std::size_t j,std::size_t h){
    for(int m=0;m<3;m++){
      const auto& v=f.x[m];auto& p=poses[m];integrate(p,{v[0],v[1],v[2],0,0,0});
      step[m][i*h+j]={float(v[0]),float(v[1]),float(v[2]),float(p.x),float(p.y),float(p.yaw)};
      weight[i][m]+=f.p[m]/double(h);
    }
  }
};
inline thread_local Tracks tracks;
template<class State,class Trajectories>void predict(State& state,Trajectories& tr,const History& history,int method,const go2_select::Limits& l,Pose origin,int model_policy=0){
  const std::size_t n=state.cvx.shape(0),h=state.cvx.shape(1);
  const Predictor initial(history,method,model_policy);
  const bool branch=initial.filter.has_value() && arx14::index()==5;
  if(branch)tracks.reset(n,h);
  for(std::size_t i=0;i<n;++i){auto predictor=initial;History hist=history;Pose p=origin;std::array<Pose,3> modes{origin,origin,origin};
    for(std::size_t j=0;j<h;++j){const std::size_t k=std::min(j+1,h-1);U u={state.cvx(i,k),state.cvy(i,k),state.cwz(i,k)};
      const S s=predictor.next(hist,u,method,l,model_policy);state.vx(i,j)=s[0];state.vy(i,j)=s[1];state.wz(i,j)=s[2];integrate(p,s);
      if(branch)tracks.save(*predictor.filter,modes,i,j,h);
      tr.x(i,j)=p.x;tr.y(i,j)=p.y;tr.yaws(i,j)=p.yaw;
    }
  }
}
}
