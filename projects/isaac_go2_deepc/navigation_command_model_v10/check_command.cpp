#include "command_core.hpp"
#include "golden_vectors.hpp"
#include <iostream>
#include <stdexcept>
void need(bool v,const char* message){if(!v)throw std::runtime_error(message);}
struct Matrix{std::vector<double> v;std::array<std::size_t,2> sh;Matrix(int n,int h):v(n*h),sh{std::size_t(n),std::size_t(h)}{}double& operator()(int i,int j){return v[i*sh[1]+j];}std::size_t shape(int axis)const{return sh[axis];}};
struct Vec{std::vector<double> v;Vec(int n):v(n){}double operator()(int j)const{return v[j];}};
struct Seq{Vec vx,vy,wz;Seq(int n):vx(n),vy(n),wz(n){}};
struct State{Matrix cvx,cvy,cwz,vx,vy,wz;State(int n,int h):cvx(n,h),cvy(n,h),cwz(n,h),vx(n,h),vy(n,h),wz(n,h){}};
struct Traj{Matrix x,y,yaws;Traj(int n,int h):x(n,h),y(n,h),yaws(n,h){}};
int main(){
 using namespace go2_command;History hist{};for(int j=0;j<6;++j)hist[j].fill(j);
 append(hist,S{1,2,3,4,5,6},U{7,8,9});need(hist[0][0]==1&&hist[4][0]==5&&hist[5][8]==9,"History shift/append");
 Pose p{0,0,0};integrate(p,S{1,0,5*std::acos(-1.),0,0,0});need(std::abs(p.x)<1e-12&&std::abs(p.y-.1)<1e-12,"End-heading integration");
 go2_select::Limits l{{-.15,-.2,-.7},{.3,.2,.7},{.06,.04,.15},.3};State s(46,30);Seq nominal(30);propose(s,nominal,{0,0,0},l);
 need(std::abs(s.cvx(5,0))<1e-14&&std::abs(s.cvx(5,1)+.06)<1e-14&&std::abs(s.cvx(5,2)+.12)<1e-14&&std::abs(s.cvx(5,3)+.15)<1e-14,"Command slew uses applied u, not measured v");
 State gaussian(451,30);Seq warm(30);for(int j=0;j<30;++j){warm.vx.v[j]=.02;gaussian.cvx(450,j)=.02;gaussian.vx(450,j)=.99;}gaussian.cvx(450,1)=.12;
 propose(gaussian,warm,{.01,0,0},l);const double e1=std::sqrt(.19)*.1;
 need(std::abs(gaussian.cvx(450,0)-.01)<1e-14&&std::abs(gaussian.cvx(450,1)-(.02+e1))<1e-14&&std::abs(gaussian.cvx(450,2)-(.02+.9*e1))<1e-14,"Gaussian branch uses raw noise with AR correlation, not body velocity");
 auto edge=go2_select::project(std::vector<U>(2,U{.3,0,0}),U{.2,.2,0},l,1);
 const double alpha=(-.008+std::sqrt(.000272))/.0104;
 need(std::abs(edge[1][0]-(.2+.06*alpha))<1e-12&&std::abs(edge[1][1]-(.2-.04*alpha))<1e-12,"Planar disk intersects command slew rectangle");
 State q(1,30);for(int j=0;j<30;++j)q.cvx(0,j)=j==0?.3:(j==1?-.06:(j==2?-.12:-.15));Traj tr(1,30);History h{};predict(q,tr,h,1,l,{0,0,0});
 need(std::abs(tr.x(0,0)+.006)<1e-12,"Executed offset1");need(std::abs(tr.x(0,29)+.438)<1e-12,"30 future intervals including final hold");
 need(q.cvx(0,0)==.3&&q.cvx(0,3)==-.15,"Predictor must not overwrite commands");
 double maxerr=0,poseerr=0;
 for(int i=0;i<golden::N;++i){History hh{};for(int j=0;j<6;++j)for(int k=0;k<9;++k)hh[j][k]=golden::history[i*54+j*9+k];Pose pp{0,0,0};
   for(int j=0;j<30;++j){U u{};for(int k=0;k<3;++k)u[k]=golden::commands[i*90+j*3+k];auto y=infer(hh,u);append(hh,y,u);integrate(pp,y);
     for(int k=0;k<6;++k)maxerr=std::max(maxerr,std::abs(y[k]-golden::prediction[i*180+j*6+k]));
     const double vals[3]={pp.x,pp.y,pp.yaw};for(int k=0;k<3;++k)poseerr=std::max(poseerr,std::abs(vals[k]-golden::poses[i*90+j*3+k]));
   }
 }
 need(maxerr<.0002&&poseerr<.0002,"C++ versus deployed Torch recursive inference");
 std::cout<<"COMMAND_MODEL_HAND_AND_RECURSIVE_GOLDEN_PASS max_state_error="<<maxerr<<" max_pose_error="<<poseerr<<"\n";
}
