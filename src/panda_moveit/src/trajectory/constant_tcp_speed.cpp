#include <iostream>
#include "panda_moveit/constant_tcp_speed.hpp"
#include "panda_moveit/tcp_timing_core.hpp"
#include "panda_moveit/cost_functions.hpp"
#include <moveit/robot_state/robot_state.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <utility>
namespace panda_moveit {
namespace {
using Msg=moveit_msgs::msg::RobotTrajectory;
constexpr double max_duration=180.0, sample_step=0.005, max_ratio=30.0;
struct Context {
  const planning_scene::PlanningScene& scene;
  moveit::core::RobotState state;
  const moveit::core::JointModelGroup* group;
  const moveit::core::LinkModel* link;
  std::vector<std::string> names;
  Eigen::Vector3d start, end, start_ref, end_ref, axis;
  double length;
  TcpTimingOptions opt;
  std::vector<double> qmin,qmax,vmin,vmax,amin,amax;
  Context(const planning_scene::PlanningScene& s,const Msg& msg,const std::string& g,
    const std::string& tcp,const std::string& frame,
    const std::vector<geometry_msgs::msg::Pose>& ref,const TcpTimingOptions& o)
    :scene(s),state(s.getCurrentState()),group(s.getRobotModel()->getJointModelGroup(g)),
      link(s.getRobotModel()->getLinkModel(tcp)),names(msg.joint_trajectory.joint_names),opt(o) {
    if(g!="fr3_arm"||tcp!="fr3_hand_tcp"||frame!="fr3_link0"||!group||!link||
       !group->isChain()||names!=group->getVariableNames()||ref.size()<2||!s.knowsFrameTransform(frame))
      throw std::runtime_error("TCP timing V1 requires matching FR3 group, TCP and base-frame reference");
    if(!std::isfinite(o.target_m_s)||o.target_m_s<=0||o.target_m_s>0.05||
       !std::isfinite(o.start_fraction)||!std::isfinite(o.end_fraction)||
       o.start_fraction<0||o.end_fraction>1||o.start_fraction>=o.end_fraction||
       !std::isfinite(o.speed_weight)||o.speed_weight<=0||
       !std::isfinite(o.acceleration_weight)||o.acceleration_weight<0||
       !std::isfinite(o.minimum_joint_margin_rad)||o.minimum_joint_margin_rad<0||o.minimum_joint_margin_rad>0.2||
       !(o.velocity_scaling>0&&o.velocity_scaling<=0.1)||!(o.acceleration_scaling>0&&o.acceleration_scaling<=0.1))
      throw std::runtime_error("Invalid TCP timing V1 settings (target 0..50 mm/s, scaling <=0.1)");
    const auto point=[](const auto& p){return Eigen::Vector3d(p.position.x,p.position.y,p.position.z);};
    start_ref=point(ref.front());end_ref=point(ref.back());
    const auto tf=s.getFrameTransform(frame);
    start=tf*start_ref;end=tf*end_ref;length=(end-start).norm();
    if(!std::isfinite(length)||length<0.005||length>0.3) throw std::runtime_error("TCP timing V1 supports straight lines 5..300 mm");
    axis=(end-start)/length;
    const auto& p=ref.front().orientation;
    Eigen::Quaterniond nominal(p.w,p.x,p.y,p.z);
    double prev=-1e-6;
    for(const auto& r:ref){
      const Eigen::Vector3d delta=tf*point(r)-start;
      const double along=axis.dot(delta);
      const auto& z=r.orientation;
      if(!delta.allFinite()|| (delta-axis*along).norm()>1e-5 || along<prev-1e-6 ||
         along>length+1e-6||orientationError(Eigen::Quaterniond(z.w,z.x,z.y,z.z),nominal)>1e-6)
        throw std::runtime_error("TCP timing V1 requires monotone straight line and fixed orientation; raster/arc unsupported");
      prev=along;
    }
    for(const auto& name:names){
      const auto& b=s.getRobotModel()->getVariableBounds(name);
      if(!b.position_bounded_||!b.velocity_bounded_||!b.acceleration_bounded_||
         b.max_velocity_<=0||b.min_velocity_>=0||b.max_acceleration_<=0||b.min_acceleration_>=0)
        throw std::runtime_error("Missing signed joint bounds: "+name);
      qmin.push_back(b.min_position_);qmax.push_back(b.max_position_);
      vmin.push_back(b.min_velocity_*o.velocity_scaling);vmax.push_back(b.max_velocity_*o.velocity_scaling);
      amin.push_back(b.min_acceleration_*o.acceleration_scaling);amax.push_back(b.max_acceleration_*o.acceleration_scaling);
    }
  }
};
std::vector<TimingPoint> unpack(const Msg& msg){
  validateTiming(msg,"TCP timing");
  std::vector<TimingPoint> out;
  const auto& jt=msg.joint_trajectory;
  if(jt.points.size()>5000||!msg.multi_dof_joint_trajectory.points.empty())throw std::runtime_error("Unsupported trajectory dimensions");
  for(const auto& p:jt.points){
    const double t=p.time_from_start.sec+1e-9*p.time_from_start.nanosec;
    if(p.positions.size()!=jt.joint_names.size()||p.velocities.size()!=p.positions.size()||p.accelerations.size()!=p.positions.size())
      throw std::runtime_error("TCP timing needs full q, dq, ddq");
    out.push_back({t,p.positions,p.velocities,p.accelerations});
  }
  if(out.front().t!=0||out.back().t>max_duration)throw std::runtime_error("TCP timing expects start at 0 and duration <=180 s");
  return out;
}
Msg pack(const Msg& base,const std::vector<TimingPoint>& timed){
  if(timed.back().t>max_duration)throw std::runtime_error("Candidate exceeds 180 s");
  Msg out=base;
  for(size_t i=0;i<timed.size();++i){
    const auto& p=timed[i];auto& q=out.joint_trajectory.points[i];
    const auto ns=static_cast<int64_t>(std::llround(p.t*1e9));
    q.time_from_start.sec=static_cast<int32_t>(ns/1000000000LL);
    q.time_from_start.nanosec=static_cast<uint32_t>(ns%1000000000LL);
    q.positions=p.q;q.velocities=p.dq;q.accelerations=p.ddq;
  }
  validateTiming(out,"Warped TCP timing");return out;
}
struct Evaluation {
  SpeedCost cost{};
  double accel_cost=0,objective=0;
  bool bounds_ok=true;
  std::vector<double> interval_mean;
};


void checkBounds(
  const Context& c,
  const TimingPoint& p,
  bool& ok)
{
  if (!ok) return;

  for (size_t j = 0; j < p.q.size(); ++j) {

    std::string reason;

    if (!std::isfinite(p.q[j]) ||
        !std::isfinite(p.dq[j]) ||
        !std::isfinite(p.ddq[j])) {
      reason = "Nonfinite value";
    }
    else if (
      p.q[j] < c.qmin[j] + c.opt.minimum_joint_margin_rad - 1e-8 ||
      p.q[j] > c.qmax[j] - c.opt.minimum_joint_margin_rad + 1e-8) {
      reason = "Joint position / margin";
    }
    else if (
      p.dq[j] < c.vmin[j] - 1e-6 ||
      p.dq[j] > c.vmax[j] + 1e-6) {
      reason = "Joint velocity";
    }
    else if (
      p.ddq[j] < c.amin[j] - 1e-6 ||
      p.ddq[j] > c.amax[j] + 1e-6) {
      reason = "Joint acceleration";
    }

    if (!reason.empty()) {
      std::cerr
        << "[TCP CONSTRAINT FAILED]"
        << " joint=" << c.names[j]
        << " reason=" << reason
        << " time=" << p.t
        << " q=" << p.q[j]
        << " dq=" << p.dq[j]
        << " ddq=" << p.ddq[j]
        << " q_min=" << c.qmin[j]
        << " q_max=" << c.qmax[j]
        << " dq_min=" << c.vmin[j]
        << " dq_max=" << c.vmax[j]
        << " ddq_min=" << c.amin[j]
        << " ddq_max=" << c.amax[j]
        << std::endl;

      ok = false;
      return;
    }
  }
}

Evaluation evaluate(Context& c,const std::vector<TimingPoint>& p,std::ostream* csv=nullptr){
  Evaluation out; std::vector<double> v,dt;std::vector<bool> mask;
  double accel_sum=0,total=0;
  for(size_t k=1;k<p.size();++k){
    const double duration=p[k].t-p[k-1].t;
    if(!std::isfinite(duration)||duration<=0||duration>60)throw std::runtime_error("Invalid TCP timing interval");
    const int n=std::max(1,static_cast<int>(std::ceil(duration/sample_step)));
    const double h=duration/n;double speed_sum=0;
    // Bounds at knots, interpolation grid and integration midpoints.
    checkBounds(c,p[k-1],out.bounds_ok);checkBounds(c,p[k],out.bounds_ok);
    for(int i=0;i<n;++i){
      const auto p_mid=sampleTiming(p[k-1],p[k],(i+0.5)/n);
      const auto p_edge=sampleTiming(p[k-1],p[k],static_cast<double>(i+1)/n);
      checkBounds(c,p_mid,out.bounds_ok);checkBounds(c,p_edge,out.bounds_ok);
      c.state.setVariablePositions(c.names,p_mid.q);c.state.update();
      Eigen::MatrixXd jac;
      if(!c.state.getJacobian(c.group,c.link,Eigen::Vector3d::Zero(),jac)||jac.rows()!=6||
         jac.cols()!=static_cast<Eigen::Index>(c.names.size()))throw std::runtime_error("TCP Jacobian failed");
      const Eigen::Map<const Eigen::VectorXd> dq(p_mid.dq.data(),p_mid.dq.size());
      const double speed=(jac.topRows(3)*dq).norm();
      const Eigen::Vector3d pos=c.state.getGlobalLinkTransform(c.link).translation();
      const double progress=c.axis.dot(pos-c.start)/c.length;
      if(!std::isfinite(progress)||!std::isfinite(speed))throw std::runtime_error("Nonfinite TCP sample");
      const bool inside=progress>=c.opt.start_fraction && progress<=c.opt.end_fraction;
      v.push_back(speed);dt.push_back(h);mask.push_back(inside);speed_sum+=h*speed;
      double a2=0;
      for(size_t j=0;j<c.names.size();++j){const double limit=std::min(c.amax[j],-c.amin[j]);const double a=p_mid.ddq[j]/limit;a2+=a*a;}
      accel_sum+=h*a2/c.names.size();total+=h;
      if(csv)*csv<<p_mid.t<<','<<speed<<','<<c.opt.target_m_s<<','<<int(inside)<<','<<progress<<','<<h<<','
        <<c.start_ref.x()<<','<<c.start_ref.y()<<','<<c.start_ref.z()<<','<<c.end_ref.x()<<','<<c.end_ref.y()<<','<<c.end_ref.z()<<','
        <<c.opt.start_fraction<<','<<c.opt.end_fraction<<'\n';
    }
    out.interval_mean.push_back(speed_sum/duration);
  }
  out.cost=tcpSpeedCost(v,dt,mask,c.opt.target_m_s);
  out.accel_cost=accel_sum/total;
  out.objective=c.opt.speed_weight*out.cost.normalized_mse+c.opt.acceleration_weight*out.accel_cost;
  if(!std::isfinite(out.objective))throw std::runtime_error("Invalid TCP timing objective");
  return out;
}
}
TcpTimingResult optimizeTcpTiming(const planning_scene::PlanningScene& scene,const Msg& msg,
  const std::string& group,const std::string& tcp,const std::string& frame,
  const std::vector<geometry_msgs::msg::Pose>& ref,const TcpTimingOptions& o,double ptol,double rtol){
  Context c(scene,msg,group,tcp,frame,ref,o);const auto base=unpack(msg);
  double start_max_velocity = 0.0;
  double end_max_velocity = 0.0;

  for(double v : base.front().dq)
    start_max_velocity =
      std::max(start_max_velocity, std::abs(v));

  for(double v : base.back().dq)
    end_max_velocity =
      std::max(end_max_velocity, std::abs(v));

  const bool repair_endpoints =
    start_max_velocity > 1e-5 ||
    end_max_velocity > 1e-5;

  std::clog
    << "[TCP timing] Start max velocity: "
    << start_max_velocity
    << " rad/s; End max velocity: "
    << end_max_velocity
    << " rad/s; Endpoint repair: "
    << (repair_endpoints ? "required" : "not required")
    << std::endl;
  const auto ref_eval=evaluate(c,base);
  // For uniform dilation, s*=E[v^2]/(target*E[v]) minimizes speed MSE alone.
  const double mean=ref_eval.cost.mean_m_s;
  const double second=o.target_m_s*o.target_m_s*(ref_eval.cost.normalized_mse-1)+2*o.target_m_s*mean;
  const double ideal=mean>1e-12?second/(o.target_m_s*mean):1.;
  const double cap=std::min(max_ratio,max_duration/base.back().t);
  const double global=std::clamp(ideal,1.,cap);
  std::vector<std::pair<std::string,std::vector<double>>> candidates;
  auto uniform=[&](const std::string& name,double s){candidates.emplace_back(name,std::vector<double>(base.size()-1,std::clamp(s,1.,cap)));};
  uniform("totg",1.);uniform("uniform_mean",mean/o.target_m_s);uniform("uniform_mse",global);
  uniform("uniform_slower",global*1.2);
  // Local interval times: ds/target, bounded below by baseline dt. Blend with
  // uniform dilation and smooth the ratio sequence before transforming derivatives.
  std::vector<double> local=ref_eval.interval_mean;
  for(double& r:local)r=std::clamp(r/o.target_m_s,1.,cap);
  for(int pass=0;pass<3;++pass){auto old=local;for(size_t i=1;i+1<local.size();++i)local[i]=.25*old[i-1]+.5*old[i]+.25*old[i+1];}
  for(double blend:{0.25,0.5,0.75,1.0})for(double factor:{1.0,1.15}){
    auto r=local;for(double& x:r)x=std::clamp(factor*((1-blend)*global+blend*x),1.,cap);
    candidates.emplace_back("local_"+std::to_string(blend)+"_"+std::to_string(factor),std::move(r));
  }
  struct Ranked{double cost;Msg msg;SpeedCost metrics;std::string name;};
  std::vector<Ranked> ranked;std::string last_error="No candidate satisfies sampled joint bounds/scaled dynamics/margin";
  for(const auto& entry:candidates){
    try{
      auto candidate_points = warpTiming(base, entry.second);

      if (repair_endpoints) {
        std::fill(candidate_points.front().dq.begin(),
                  candidate_points.front().dq.end(), 0.0);

        std::fill(candidate_points.back().dq.begin(),
                  candidate_points.back().dq.end(), 0.0);

        std::fill(candidate_points.front().ddq.begin(),
                  candidate_points.front().ddq.end(), 0.0);

        std::fill(candidate_points.back().ddq.begin(),
                  candidate_points.back().ddq.end(), 0.0);
      }

      Msg candidate = pack(msg, candidate_points);
      const auto score=evaluate(c,unpack(candidate));
      if(score.bounds_ok)
        ranked.push_back({
          score.objective,
          std::move(candidate),
          score.cost,
          entry.first +
            (repair_endpoints ? "_rest_to_rest" : "")
        });
    }catch(const std::exception& e){last_error=e.what();}
  }
  std::stable_sort(ranked.begin(),ranked.end(),[](const auto& a,const auto& b){return a.cost<b.cost;});
  for(auto& r:ranked){
    try{
      // Mandatory existing collision, interpolated q/dq/ddq, TCP and progress checks.
      validateExecutionSamples(scene,r.msg,group,tcp,frame,ref,ptol,rtol);
      return {std::move(r.msg),ref_eval.cost,r.metrics,ref_eval.objective,r.cost,r.name};
    }catch(const std::exception& e){last_error=e.what();}
  }
  throw std::runtime_error("TCP timing: no validated candidate: "+last_error);
}
SpeedCost writeTcpSpeedReport(const planning_scene::PlanningScene& scene,const Msg& msg,
  const std::string& group,const std::string& tcp,const std::string& frame,
  const std::vector<geometry_msgs::msg::Pose>& ref,const TcpTimingOptions& o,const std::string& file){
  Context c(scene,msg,group,tcp,frame,ref,o);
  std::ofstream out(file);if(!out)throw std::runtime_error("Cannot open TCP speed CSV: "+file);
  out<<std::setprecision(16)<<"time_s,tcp_speed_m_s,target_m_s,in_process,path_fraction,dt_s,start_x_m,start_y_m,start_z_m,end_x_m,end_y_m,end_z_m,process_start_fraction,process_end_fraction\n";
  const auto result=evaluate(c,unpack(msg),&out);out.flush();if(!out)throw std::runtime_error("Cannot write TCP speed CSV");return result.cost;
}
}
