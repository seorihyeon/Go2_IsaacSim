#pragma once
#include <array>
#include <cmath>
#include <algorithm>
#include "imm_weights.hpp"
namespace imm16 {
using V=std::array<double,3>;
using A=std::array<V,3>;
struct Filter {
 V p{},prev{}; A x{},var{};
 template<class H> explicit Filter(const H &h){
   for(int j=0;j<3;j++){
     p[j]=prior[j];prev[j]=h[0][6+j];
     for(int k=0;k<3;++k){x[j][k]=h[0][k];var[j][k]=R[k];}
   }
   for(int i=1;i<6;i++){
     const V u={h[i][6],h[i][7],h[i][8]},v={h[i][0],h[i][1],h[i][2]};
     step(u,&v);
   }
 }
 V step(const V &u,const V* observed=nullptr){
   double f[]={u[0],std::abs(u[1]),std::abs(u[2]),prev[0],std::abs(prev[1]),std::abs(prev[2]),std::abs(u[0]-prev[0]),std::abs(u[1]-prev[1]),std::abs(u[2]-prev[2])};
   A joint{},next{},cov{};V base{},out{},logp{};
   for(int i=0;i<3;i++){
     int id=int(root[i]);const double* z=nodes+7*id;
     for(int l=0;l<int(depth[0]) && int(z[2])!=id;l++){
       id=int(z[f[int(z[0])]<=z[1]?2:3]);z=nodes+7*id;
     }
     for(int j=0;j<3;j++){joint[i][j]=p[i]*z[4+j];base[j]+=joint[i][j];}
   }
   for(int j=0;j<3;j++){
     if(observed)logp[j]=std::log(base[j]);
     for(int k=0;k<3;k++){
       double mu=0,v=0;
       for(int i=0;i<3;i++){
         const double weight=joint[i][j]/base[j];
         mu+=weight*x[i][k];v+=weight*(var[i][k]+x[i][k]*x[i][k]);
       }
       const double *b=coef+8*(3*j+k);
       double pred=b[0]*mu+b[7];for(int i=0;i<3;++i)pred+=u[i]*b[1+i]+prev[i]*b[4+i];
       double pv=b[0]*b[0]*(v-mu*mu)+Q[3*j+k];
       if(observed){
         const double e=(*observed)[k]-pred,S=pv+R[k];
         logp[j]-=.5*(e*e/S+std::log(S));
         pred+=e*pv/S;pv*=R[k]/S;
       }
       next[j][k]=pred;cov[j][k]=pv;
     }
   }
   if(observed){
     double peak=*std::max_element(logp.begin(),logp.end()),sum=0;
     for(int i=0;i<3;++i){base[i]=std::exp(logp[i]-peak);sum+=base[i];}
     for(auto& b:base)b/=sum;
   }
   prev=u;x=next;var=cov;p=base;
   for(int i=0;i<3;++i)for(int k=0;k<3;++k)out[k]+=p[i]*x[i][k];
   return out;
 }
};
}
