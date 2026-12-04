#include "panda_moveit/tcp_timing_core.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace panda_moveit {
namespace {
void check(const TimingPoint& p, size_t n) {
  if (!std::isfinite(p.t) || p.q.size()!=n || p.dq.size()!=n || p.ddq.size()!=n)
    throw std::invalid_argument("Invalid timing point");
  for (const auto* v : {&p.q,&p.dq,&p.ddq})
    for(double x:*v) if(!std::isfinite(x)) throw std::invalid_argument("Nonfinite timing point");
}
}
TimingPoint sampleTiming(const TimingPoint& a,const TimingPoint& b,double u) {
  const size_t n=a.q.size();
  check(a,n); check(b,n);
  const double dt=b.t-a.t;
  if (!n || !(dt>0) || !std::isfinite(dt) || !std::isfinite(u) || u<0 || u>1)
    throw std::invalid_argument("Invalid spline interval");
  TimingPoint p{a.t+u*dt,std::vector<double>(n),std::vector<double>(n),std::vector<double>(n)};
  for(size_t j=0;j<n;++j){
    const double c0=a.q[j], c1=dt*a.dq[j], c2=0.5*dt*dt*a.ddq[j];
    const double D=b.q[j]-c0-c1-c2, V=dt*b.dq[j]-c1-2*c2, A=dt*dt*b.ddq[j]-2*c2;
    const double c3=10*D-4*V+0.5*A,c4=-15*D+7*V-A,c5=6*D-3*V+0.5*A;
    p.q[j]=c0+u*(c1+u*(c2+u*(c3+u*(c4+u*c5))));
    p.dq[j]=(c1+u*(2*c2+u*(3*c3+u*(4*c4+u*5*c5))))/dt;
    p.ddq[j]=(2*c2+u*(6*c3+u*(12*c4+u*20*c5)))/(dt*dt);
  }
  return p;
}
std::vector<TimingPoint> warpTiming(const std::vector<TimingPoint>& base,
  const std::vector<double>& r) {
  if(base.size()<2 || r.size()+1!=base.size() || base.front().q.empty() ||
     std::abs(base.front().t)>1e-9) throw std::invalid_argument("Invalid time warp size/start");
  const size_t n=base.size();
  std::vector<double> dt(n-1);
  for(size_t i=0;i<n;++i) check(base[i],base.front().q.size());
  for(size_t i=0;i+1<n;++i){
    dt[i]=base[i+1].t-base[i].t;
    if(!std::isfinite(dt[i])||dt[i]<=0||!std::isfinite(r[i])||r[i]<1.0)
      throw std::invalid_argument("V1 only permits time dilation");
  }
  auto out=base;
  out[0].t=0;
  for(size_t i=0;i<n;++i){
    double rate, derivative=0;
    if(i==0) rate=r.front();
    else if(i==n-1) rate=r.back();
    else {
      rate=(r[i-1]*dt[i]+r[i]*dt[i-1])/(dt[i-1]+dt[i]);
      derivative=2*(r[i]-r[i-1])/(dt[i-1]+dt[i]);
    }
    if(i) out[i].t=out[i-1].t+dt[i-1]*r[i-1];
    for(size_t j=0;j<base[i].q.size();++j){
      out[i].dq[j]=base[i].dq[j]/rate;
      out[i].ddq[j]=base[i].ddq[j]/(rate*rate)-base[i].dq[j]*derivative/(rate*rate*rate);
    }
    check(out[i],base.front().q.size());
  }
  return out;
}
}
