#include "panda_moveit/tcp_speed_cost.hpp"
#include "panda_moveit/tcp_timing_core.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace panda_moveit;
void near(double a,double b,double tol=1e-10){if(!std::isfinite(a)||std::abs(a-b)>tol)throw std::runtime_error("Test mismatch");}
int main(){
  auto c=tcpSpeedCost({.02,.01,100.},{1.,3.,2.},{true,true,false},.01);
  near(c.normalized_mse,.25); near(c.rmse_m_s,.005); near(c.mean_m_s,.0125); near(c.in_band_fraction,.75);
  near(tcpSpeedCost({.01},{1.},{true},.01).normalized_mse,0.);
  bool rejected=false;try{tcpSpeedCost({.01},{1.},{false},.01);}catch(const std::exception&){rejected=true;}
  if(!rejected)throw std::runtime_error("Empty mask accepted");
  std::vector<TimingPoint> p{{0,{0},{0},{0}},{1,{.01},{.02},{0}},{2,{.02},{0},{0}}};
  auto w=warpTiming(p,{2.,2.}); near(w.back().t,4.);
  for(size_t k=0;k<2;++k)for(int i=0;i<=20;++i){
    auto a=sampleTiming(p[k],p[k+1],i/20.); auto b=sampleTiming(w[k],w[k+1],i/20.);
    near(a.q[0],b.q[0]); near(a.dq[0]/2,b.dq[0]); near(a.ddq[0]/4,b.ddq[0]);
  }
  auto local=warpTiming(p,{2.,3.});near(local.back().t,5.);near(local[1].q[0],p[1].q[0]);
  std::cout<<"PASS: time-weighted speed cost, mask and candidate time warp\n";
}
