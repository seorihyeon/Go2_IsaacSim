#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <vector>
#include "selection_core.hpp"
#include "response_weights.hpp"
namespace go2_command {
using U=go2_select::U;using S=std::array<double,6>;using Row=std::array<double,9>;using History=std::array<Row,6>;
inline S infer(const History& h,const U& u){
  double x[57],a[32],b[32];
  for(int j=0;j<6;++j){for(int k=0;k<6;++k)x[j*9+k]=(h[j][k]-weights::mean[k])/weights::scale[k];for(int k=0;k<3;++k)x[j*9+6+k]=h[j][6+k]/weights::uscale[k];}
  for(int k=0;k<3;++k)x[54+k]=u[k]/weights::uscale[k];
  for(int j=0;j<32;++j){double z=weights::b0[j];for(int k=0;k<57;++k)z+=weights::w0[j*57+k]*x[k];a[j]=std::tanh(z);}
  for(int j=0;j<32;++j){double z=weights::b1[j];for(int k=0;k<32;++k)z+=weights::w1[j*32+k]*a[k];b[j]=std::tanh(z);}
  S out{};for(int j=0;j<6;++j){double z=weights::b2[j];for(int k=0;k<32;++k)z+=weights::w2[j*32+k]*b[k];out[j]=weights::center[j]+weights::radius[j]*std::tanh(z);}return out;
}
inline void append(History& h,const S& s,const U& u){for(int j=0;j<5;++j)h[j]=h[j+1];for(int k=0;k<6;++k)h[5][k]=s[k];for(int k=0;k<3;++k)h[5][6+k]=u[k];}
inline S next(History& h,const U& u,int method,const go2_select::Limits& l){
  S s{};if(method==2)s=infer(h,u);else{for(int k=0;k<6;++k)s[k]=h[5][k];for(int k=0;k<3;++k)s[k]=std::clamp(u[k],s[k]-l.delta[k],s[k]+l.delta[k]);}
  append(h,s,u);return s;
}
struct Pose{double x,y,yaw;};
inline void integrate(Pose& p,const S& s,double dt=.1){p.yaw+=dt*s[2];const double c=std::cos(p.yaw),sn=std::sin(p.yaw);p.x+=dt*(c*s[0]-sn*s[1]);p.y+=dt*(sn*s[0]+c*s[1]);}
inline U target(int i){const double xs[5]={-.15,-.075,0,.15,.30},ys[3]={-.20,0,.20},ws[3]={-.70,0,.70};i%=45;return {xs[i%5],ys[(i/5)%3],ws[(i/15)%3]};}
template<class State,class Sequence>void propose(State& state,const Sequence& nominal,const U& previous,const go2_select::Limits& l){
  const std::size_t n=state.cvx.shape(0),h=state.cvx.shape(1);
  for(std::size_t i=0;i<n;++i){
    std::vector<U> seq(h);seq[0]=previous;U e{};
    for(std::size_t j=1;j<h;++j){
      if(i<450)seq[j]=target(i);
      else{const U raw={state.cvx(i,j)-nominal.vx(j),state.cvy(i,j)-nominal.vy(j),state.cwz(i,j)-nominal.wz(j)};
        for(int k=0;k<3;++k)e[k]=.9*e[k]+std::sqrt(.19)*raw[k];seq[j]={nominal.vx(j)+e[0],nominal.vy(j)+e[1],nominal.wz(j)+e[2]};}
    }
    seq=go2_select::project(std::move(seq),previous,l,1);
    for(std::size_t j=0;j<h;++j){state.cvx(i,j)=seq[j][0];state.cvy(i,j)=seq[j][1];state.cwz(i,j)=seq[j][2];}
  }
}
template<class State,class Trajectories>void predict(State& state,Trajectories& tr,const History& history,int method,const go2_select::Limits& l,Pose origin){
  const std::size_t n=state.cvx.shape(0),h=state.cvx.shape(1);
  for(std::size_t i=0;i<n;++i){History hist=history;Pose p=origin;
    for(std::size_t j=0;j<h;++j){const std::size_t k=std::min(j+1,h-1);U u={state.cvx(i,k),state.cvy(i,k),state.cwz(i,k)};
      const S s=next(hist,u,method,l);state.vx(i,j)=s[0];state.vy(i,j)=s[1];state.wz(i,j)=s[2];integrate(p,s);
      tr.x(i,j)=p.x;tr.y(i,j)=p.y;tr.yaws(i,j)=p.yaw;
    }
  }
}
}
