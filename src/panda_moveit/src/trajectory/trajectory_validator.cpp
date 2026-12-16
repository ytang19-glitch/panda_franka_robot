#include "panda_moveit/reference_tracker.hpp"
#include "panda_moveit/cost_functions.hpp"
#include <rclcpp/duration.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <set>
namespace panda_moveit {
void validateTiming(const moveit_msgs::msg::RobotTrajectory& t,const std::string& label){
  const auto& p=t.joint_trajectory.points;
  const auto n=t.joint_trajectory.joint_names.size();
  if(n==0||p.size()<2) throw std::runtime_error(label+": empty trajectory");
  int64_t previous=-1;
  for(const auto& x:p){
    const auto ns=rclcpp::Duration(x.time_from_start).nanoseconds();
    if(ns<0||ns<=previous||x.positions.size()!=n) throw std::runtime_error(label+": invalid timing/dimensions");
    for(const auto& v:{x.positions,x.velocities,x.accelerations}) {
      if(!v.empty()&&v.size()!=n) throw std::runtime_error(label+": invalid vector size");
      for(double y:v) if(!std::isfinite(y)) throw std::runtime_error(label+": nonfinite value");
    }
    previous=ns;
  }
}
void validateExecutionSamples(const planning_scene::PlanningScene& scene,
  const moveit_msgs::msg::RobotTrajectory& t,const std::string& group,
  const std::string& tcp,const std::string& frame,
  const std::vector<geometry_msgs::msg::Pose>& reference,double ptol,double rtol,double minimum_joint_margin) {
  if (!std::isfinite(minimum_joint_margin) || minimum_joint_margin < 0.0)
    throw std::invalid_argument("Invalid execution joint-margin floor");
  validateTiming(t,"Execution preflight");
  const auto& jt=t.joint_trajectory;
  const auto model=scene.getRobotModel();
  const auto* jmg=model->getJointModelGroup(group);
  const auto* link=model->getLinkModel(tcp);
  if(!jmg||!link||jt.joint_names.size()!=jmg->getVariableNames().size()||
     std::set<std::string>(jt.joint_names.begin(),jt.joint_names.end())!=
     std::set<std::string>(jmg->getVariableNames().begin(),jmg->getVariableNames().end()))
    throw std::runtime_error("Execution joint or link mismatch");
  const size_t n=jt.joint_names.size();
  if(rclcpp::Duration(jt.points.front().time_from_start).nanoseconds()!=0)
    throw std::runtime_error("Expected trajectory to start at time zero");
  for(const auto& p:jt.points)
    if(p.velocities.size()!=n||p.accelerations.size()!=n)
      throw std::runtime_error("Preflight requires full position/velocity/acceleration samples");
  for(size_t j=0;j<n;++j){
    const auto& b=model->getVariableBounds(jt.joint_names[j]);
    if(!b.position_bounded_||!b.velocity_bounded_||!b.acceleration_bounded_||
       b.max_velocity_<=0||b.max_acceleration_<=0)
      throw std::runtime_error("Missing joint bounds: "+jt.joint_names[j]);
  }
  // Transform the original geometric reference into model coordinates.
  std::vector<Eigen::Vector3d> ref;
  Eigen::Quaterniond nominal=Eigen::Quaterniond::Identity();
  if(!reference.empty()){
    if(reference.size()<2||!scene.knowsFrameTransform(frame))
      throw std::runtime_error("Missing process reference or frame");
    const auto tf=scene.getFrameTransform(frame);
    for(const auto& p:reference){
      ref.push_back(tf*Eigen::Vector3d(p.position.x,p.position.y,p.position.z));
      Eigen::Quaterniond rot(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
      rot=(Eigen::Quaterniond(tf.linear())*rot).normalized();
      if(ref.size()==1) nominal=rot;
      else if(orientationError(rot,nominal)>1e-6)
        throw std::runtime_error("Execution preflight supports constant orientation references only");
    }
  }
  moveit::core::RobotState state(scene.getCurrentState());
  double progress=-1.0;
  std::vector<double> arc(ref.size(),0.0);
  for(size_t k=1;k<ref.size();++k) arc[k]=arc[k-1]+(ref[k]-ref[k-1]).norm();
  // The default JTC spline uses quintic interpolation with all derivatives supplied.
  // Check at <= 5 ms and include endpoints. This is sampled, not continuous validation.
  for(size_t k=1;k<jt.points.size();++k){
    const auto& a=jt.points[k-1]; const auto& b=jt.points[k];
    const double dt=(rclcpp::Duration(b.time_from_start)-rclcpp::Duration(a.time_from_start)).seconds();
    if(!std::isfinite(dt)||dt<=0||dt>60) throw std::runtime_error("Invalid execution interval");
    const int steps=std::max(1,static_cast<int>(std::ceil(dt/0.005)));
    for(int i=(k==1?0:1);i<=steps;++i){
      const double u=static_cast<double>(i)/steps;
      std::vector<double> q(n);
      for(size_t j=0;j<n;++j){
        const double c0=a.positions[j], c1=dt*a.velocities[j], c2=0.5*dt*dt*a.accelerations[j];
        const double D=b.positions[j]-c0-c1-c2;
        const double V=dt*b.velocities[j]-c1-2*c2;
        const double A=dt*dt*b.accelerations[j]-2*c2;
        const double c3=10*D-4*V+0.5*A, c4=-15*D+7*V-A, c5=6*D-3*V+0.5*A;
        q[j]=c0+u*(c1+u*(c2+u*(c3+u*(c4+u*c5))));
        const double v=(c1+u*(2*c2+u*(3*c3+u*(4*c4+u*5*c5))))/dt;
        const double acc=(2*c2+u*(6*c3+u*(12*c4+u*20*c5)))/(dt*dt);
        const auto& bounds=model->getVariableBounds(jt.joint_names[j]);
        if(!std::isfinite(q[j])||!std::isfinite(v)||!std::isfinite(acc)||
           q[j]<bounds.min_position_+minimum_joint_margin-1e-8||
           q[j]>bounds.max_position_-minimum_joint_margin+1e-8||
           v<bounds.min_velocity_-1e-6||v>bounds.max_velocity_+1e-6||
           acc<bounds.min_acceleration_-1e-6||acc>bounds.max_acceleration_+1e-6)
          throw std::runtime_error("Sampled joint limit violation: "+jt.joint_names[j]);
      }
      state.setVariablePositions(jt.joint_names,q); state.update();
      if(!state.satisfiesBounds()||scene.isStateColliding(state))
        throw std::runtime_error("Sampled execution state invalid or colliding");
      if(!ref.empty()){
        const auto pose=state.getGlobalLinkTransform(link);
        const Eigen::Vector3d pos=pose.translation();
        double best=std::numeric_limits<double>::infinity(), along=0;
        for(size_t r=1;r<ref.size();++r){
          const Eigen::Vector3d d=ref[r]-ref[r-1];
          const double f=d.squaredNorm()>1e-16?std::clamp((pos-ref[r-1]).dot(d)/d.squaredNorm(),0.0,1.0):0.0;
          const double dist=(pos-ref[r-1]-f*d).norm();
          if(dist<best){best=dist;along=arc[r-1]+f*d.norm();}
        }
        if(best>ptol||orientationError(Eigen::Quaterniond(pose.linear()),nominal)>rtol||
           along+ptol<progress)
          throw std::runtime_error("Sampled TCP path/orientation/progress violation");
        progress=std::max(progress,along);
        if((k==1&&i==0&&(pos-ref.front()).norm()>ptol)||
           (k+1==jt.points.size()&&i==steps&&(pos-ref.back()).norm()>ptol))
          throw std::runtime_error("Process endpoint differs from reference");
      }
    }
  }
}
}
