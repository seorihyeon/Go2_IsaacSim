#include "proposal_score.hpp"
#include <array>
#include <vector>
#include <cmath>
#include <iostream>
#include <stdexcept>
void need(bool v,const char* msg){if(!v)throw std::runtime_error(msg);}
struct Tensor{std::vector<float> v;float& operator()(std::size_t i){return v[i];}};
std::vector<double> weights(const Tensor& t,double temp){double min=t.v[0];for(float x:t.v)min=std::min(min,double(x));std::vector<double>w;double z=0;for(float x:t.v){w.push_back(std::exp(-(x-min)/temp));z+=w.back();}for(auto& x:w)x/=z;return w;}
int main(){
 need(go2_score::body_method(0)==0&&go2_score::body_method(2)==2&&go2_score::body_method(3)==2,"raw3 must keep NN body method2");
 need(go2_score::policy(0)==0&&go2_score::policy(2)==0&&go2_score::policy(3)==1,"score registry");
 Tensor base{{1,2}},legacy{{-3,-8}};
 for(int raw:{0,2}){auto value=legacy;go2_score::apply(value,base,raw);need(value.v==legacy.v,"Original and legacy NN must preserve cross");}
 auto fixed=legacy;go2_score::apply(fixed,base,3);need(fixed.v==base.v,"Prior must restore exact critic base");need(weights(fixed,1)[0]>.5&&weights(legacy,1)[0]<.5,"Score ranking flip");
 Tensor hand{{0,float(std::log(3.))}};auto w=weights(hand,1);need(std::abs(w[0]-.75)<1e-7&&std::abs(w[1]-.25)<1e-7,"Hand Gibbs 3/4,1/4");
 Tensor equal{{5,5,5}};for(double x:weights(equal,.1))need(std::abs(x-1./3)<1e-14,"Equal costs uniform slots");
 Tensor duplicated{{0,float(std::log(3.)),0,float(std::log(3.))}};auto d=weights(duplicated,1);need(std::abs((d[0]+d[2])-w[0])<1e-14,"Full replication invariant");
 Tensor atoms{{0,0,0}};auto a=weights(atoms,.1);need(std::abs(a[0]+a[1]-2./3)<1e-14,"Duplicated type carries2/3 prior mass");
 Tensor huge{{100000000,100000000}},cancelled{{100000008,100000016}};go2_score::apply(cancelled,huge,3);need(cancelled.v==huge.v,"Deep base restore exact at large scores");
 bool rejected=false;try{go2_score::policy(4);}catch(const std::invalid_argument&){rejected=true;}need(rejected,"Unknown raw mode rejected");
 std::cout<<"SCORE_POLICY_GIBBS_MAPPING_HAND_PASS\n";
}
