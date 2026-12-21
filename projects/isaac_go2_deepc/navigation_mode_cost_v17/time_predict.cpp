// Run the actual controller prediction over a physical history and a recorded 2000x30 bank.
#include <fstream>
#include <iostream>
#include <iomanip>
#include <chrono>
#include <string>
#include "instrumented/command_core.hpp"
struct Matrix{
 std::vector<float> value=std::vector<float>(60000);
 size_t shape(int i) const {return i?30:2000;}
 float& operator()(size_t i,size_t j){return value[30*i+j];}
};
struct State{Matrix cvx,cvy,cwz,vx,vy,wz;};
struct Paths{Matrix x,y,yaws;};
int main(int argc,char** argv){
 using namespace go2_command;
 if(argc!=3)return 10;
 std::ifstream f(argv[1],std::ios::binary);
 History history{};Pose origin{};State state;Paths paths;
 f.read((char*)&history,sizeof(history));f.read((char*)&origin,sizeof(origin));
 for(Matrix *m:{&state.cvx,&state.cvy,&state.cwz})f.read((char*)m->value.data(),60000*sizeof(float));
 if(!f.good()||f.peek()!=EOF)return 11;
 go2_select::Limits l{};
 std::cout<<std::setprecision(12);
 for(int rep=0;rep<6;++rep){
  auto t=std::chrono::steady_clock::now();
  predict(state,paths,history,2,l,origin,1);
  double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count();
  double sum=0.;
  for(Matrix *m:{&state.vx,&state.vy,&state.wz,&paths.x,&paths.y,&paths.yaws})for(auto v:m->value)sum+=v;
  std::cout<<arx14::index()<<","<<rep<<","<<ms<<","<<sum<<"\n";
 }
 std::ofstream out(argv[2],std::ios::binary);
 for(Matrix *m:{&state.vx,&state.vy,&state.wz,&paths.x,&paths.y,&paths.yaws})out.write((char*)m->value.data(),60000*sizeof(float));
 if(arx14::index()==5){
   std::ofstream branches(std::string(argv[2])+".modes",std::ios::binary);
   for(const auto& m:tracks.step)for(const auto& v:m){
      const float z[]={v.vx,v.vy,v.wz,v.x,v.y,v.yaw};
      branches.write((const char*)z,sizeof(z));
   }
   if(!branches.good())return 13;
 }
 return out.good()?0:12;
}
