#pragma once
#include <cstdlib>
#include <cstring>
#include "arx_weights.hpp"
namespace arx14 {
inline int index(){
  static const int code=[](){
    const char *name=std::getenv("GO2_ARX_MODEL");
    const char *list[]={"arx","poly","piece","mlp","imm","branch"};
    for(int k=0;k<6;++k)if(name&&std::strcmp(name,list[k])==0)return k;
    std::abort();
  }();
  return code;
}
template<class U> inline std::array<double,6> eval(const double *x,const U& u,int id){
  int r=0;
  if(id==2) r=u[0]>=-.01?4:(std::abs(u[2])>=gate[2]?3:(std::abs(u[1])>=gate[1]?2:(u[0]<=gate[0]?1:0)));
  const double *w=id==0?arx:(id==1?poly:piece+348*r);
  double q[42];int n=0;
  if(id==1)for(int t=0;t<7;++t){
    const double *v=x+(t==6?54:t*9+6);
    for(int i=0;i<3;++i)for(int j=i;j<3;++j)q[n++]=v[i]*v[j];
  }
  std::array<double,6> y{};
  for(int j=0;j<6;++j){
    double a=w[57+n];
    for(int i=0;i<57;++i)a+=w[i]*x[i];
    for(int i=0;i<n;++i)a+=w[57+i]*q[i];
    y[j]=a;w+=58+n;
  }
  return y;
}
}
