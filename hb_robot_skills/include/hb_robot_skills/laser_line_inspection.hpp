#pragma once
#include "hb_robot_skills/laser_line_evidence.hpp"
#include "hb_robot_skills/isolated_callback_node.hpp"
#include "hb_robot_skills/motion/transit_planner.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <tf2_ros/buffer.h>
#include <hb_robot_interfaces/action/inspect_cut.hpp>
#include <deque>
#include <mutex>
#include <set>

namespace hb_robot_skills {
using LaserPlan=moveit::planning_interface::MoveGroupInterface::Plan;
struct LaserSweepPlan {
  LaserLineGeometry geometry;
  std::vector<LaserPlan> legs; // station->start, measured LIN, end->same station
};

inline double laserJointDelta(const moveit::core::RobotState& a,const moveit::core::RobotState& b,
    const moveit::core::JointModelGroup* group) {
  double result=0;
  // Unwrapped differences deliberately reject a full revolution/configuration flip.
  for(const auto& name:group->getVariableNames())
    result=std::max(result,std::abs(a.getVariablePosition(name)-b.getVariablePosition(name)));
  return result;
}

inline const moveit::core::LinkModel* rigidAssembly(const moveit::core::LinkModel* link) {
  while(link && link->getParentJointModel() &&
        link->getParentJointModel()->getType()==moveit::core::JointModel::FIXED && link->getParentLinkModel())
    link=link->getParentLinkModel();
  return link;
}

inline LaserSweepPlan planLaserSweep(moveit::planning_interface::MoveGroupInterface& move,
    const rclcpp::Logger& logger,const std::string& ik_link,const LaserLineGeometry& geometry,
    const moveit::core::RobotState& station,const LaserLineConfig& config,
    const motion::TransitPlannerOptions& transit,const planning_scene::PlanningSceneConstPtr& nominal) {
  const auto* group=station.getJointModelGroup(move.getName());
  const auto* sensor=station.getRobotModel()->getLinkModel(config.sensor_frame);
  const auto* ik=station.getRobotModel()->getLinkModel(ik_link);
  if(!group||!sensor||!ik||rigidAssembly(sensor)!=rigidAssembly(ik))
    throw std::runtime_error("laser_line requires a calibrated URDF sensor link rigidly attached to the camera IK assembly");
  const Eigen::Isometry3d link_from_sensor=station.getGlobalLinkTransform(ik_link).inverse()*
      station.getGlobalLinkTransform(config.sensor_frame);
  const auto valid=[&](const moveit::core::RobotState& q) {
    return q.satisfiesBounds(group)&&!transit.scene->isStateColliding(q,move.getName())&&
        (!nominal||!nominal->isStateColliding(q,move.getName()));
  };
  const auto validatePlan=[&](const LaserPlan& plan) {
    if(!transit.scene->isPathValid(plan.start_state_,plan.trajectory_,move.getName())||
       (nominal&&!nominal->isPathValid(plan.start_state_,plan.trajectory_,move.getName()))) return false;
    robot_trajectory::RobotTrajectory trajectory(move.getRobotModel(),move.getName());
    trajectory.setRobotTrajectoryMsg(station,plan.start_state_,plan.trajectory_);
    if(trajectory.empty()) return false;
    for(size_t i=0;i<trajectory.getWayPointCount();++i) {
      const auto& q=trajectory.getWayPoint(i);
      if(laserJointDelta(q,station,group)>config.station_delta||!valid(q)) return false;
      if(i) {
        const auto& prev=trajectory.getWayPoint(i-1);
        const auto steps=std::max<size_t>(1,std::ceil(laserJointDelta(prev,q,group)/.01));
        for(size_t j=1;j<steps;++j) {
          auto between=prev;prev.interpolate(q,double(j)/steps,between);between.update();
          if(!valid(between)) return false;
        }
      }
    }
    return true;
  };
  std::string failure="no continuous IK branch";
  for(bool flip:{false,true}) {
    motion::PlanningBudgetScope::check("laser sweep sampling");
    robot_trajectory::RobotTrajectory linear(move.getRobotModel(),move.getName());
    auto state=station;bool solved=true;
    const auto steps=std::max<size_t>(1,std::ceil(geometry.length/config.step));
    if(steps>2000) throw std::runtime_error("Laser sweep exceeds waypoint budget");
    for(size_t i=0;i<=steps;++i) {
      motion::PlanningBudgetScope::check("laser sweep IK");
      const auto previous=state;
      const auto target=geometry.pose(double(i)/steps,config.standoff,flip);
      const Eigen::Isometry3d body=target*link_from_sensor.inverse();
      if(!state.setFromIK(group,body,ik_link,.03)) {failure="linear_ik";solved=false;break;}
      state.update();
      const Eigen::Isometry3d actual=state.getGlobalLinkTransform(config.sensor_frame);
      if((actual.translation()-target.translation()).norm()>.0005||
          Eigen::AngleAxisd(actual.linear()*target.linear().transpose()).angle()>.005||
          laserJointDelta(state,station,group)>config.station_delta||
          (i&&laserJointDelta(state,previous,group)>config.joint_step)||!valid(state)) {
        failure="pose_joint_or_collision_bound";solved=false;break;
      }
      if(i) {
        // Joint interpolation between Cartesian samples must also remain on the line.
        const auto n=std::max<size_t>(2,std::ceil(laserJointDelta(previous,state,group)/.01));
        for(size_t k=1;k<n;++k) {
          auto mid=previous;previous.interpolate(state,double(k)/n,mid);mid.update();
          const auto wanted=geometry.pose((i-1+double(k)/n)/steps,config.standoff,flip);
          const auto pose=mid.getGlobalLinkTransform(config.sensor_frame);
          if(!valid(mid)||(pose.translation()-wanted.translation()).norm()>.001||
              Eigen::AngleAxisd(pose.linear()*wanted.linear().transpose()).angle()>.01) {
            failure="linear_interpolation_or_collision";solved=false;break;
          }
        }
        if(!solved) break;
      }
      linear.addSuffixWayPoint(state,0.);
    }
    if(!solved) continue;
    trajectory_processing::IterativeParabolicTimeParameterization timing;
    if(!timing.computeTimeStamps(linear,transit.velocity_scaling,transit.acceleration_scaling)) {
      failure="linear_time_parameterization";continue;
    }
    LaserPlan scan;moveit::core::robotStateToRobotStateMsg(linear.getFirstWayPoint(),scan.start_state_);
    linear.getRobotTrajectoryMsg(scan.trajectory_);
    // Stretch only: retain joint velocity/acceleration limits and cap sensor speed.
    double stretch=1.;
    for(size_t i=1;i<linear.getWayPointCount();++i) {
      const double dt=linear.getWayPointDurationFromPrevious(i);
      const double ds=(linear.getWayPoint(i).getGlobalLinkTransform(config.sensor_frame).translation()-
          linear.getWayPoint(i-1).getGlobalLinkTransform(config.sensor_frame).translation()).norm();
      if(dt<=0.) throw std::runtime_error("Laser sweep has nonpositive time step");
      stretch=std::max(stretch,ds/(dt*config.speed));
      // Bound instantaneous sensor speed from the sampled joint velocities too.
      Eigen::MatrixXd jacobian;
      if(linear.getWayPoint(i).getJacobian(group,sensor,Eigen::Vector3d::Zero(),jacobian)) {
        std::vector<double> velocities;linear.getWayPoint(i).copyJointGroupVelocities(group,velocities);
        const Eigen::Map<const Eigen::VectorXd> v(velocities.data(),velocities.size());
        stretch=std::max(stretch,(jacobian.topRows(3)*v).norm()/config.speed);
      }
    }
    stretch*=1.01;
    for(auto& point:scan.trajectory_.joint_trajectory.points) {
      point.time_from_start=rclcpp::Duration::from_seconds(rclcpp::Duration(point.time_from_start).seconds()*stretch);
      for(auto& v:point.velocities) v/=stretch;
      for(auto& a:point.accelerations) a/=(stretch*stretch);
    }
    const double duration=rclcpp::Duration(scan.trajectory_.joint_trajectory.points.back().time_from_start).seconds();
    if(duration>config.max_duration) {failure="sweep_duration_limit";continue;}
    auto options=transit;options.home_joints.clear();
    options.validate=[&](const auto& p){return (!transit.validate||transit.validate(p))&&validatePlan(p);};
    auto entry=motion::planTransit(move,logger,station,linear.getFirstWayPoint(),options);
    if(!entry) {failure="station_to_laser_start";continue;}
    auto exit=motion::planTransit(move,logger,linear.getLastWayPoint(),station,options);
    if(!exit) {failure="laser_end_to_station";continue;}
    if(!validatePlan(*entry)||!validatePlan(scan)||!validatePlan(*exit)) {failure="sweep_scene_or_branch";continue;}
    RCLCPP_INFO(logger,"[KERF LASER PLAN] length_mm=%.1f standoff_mm=%.1f speed_mm_s=%.2f duration_s=%.2f points=%zu flip=%d; station round trip included",
        geometry.length*1000,config.standoff*1000,config.speed*1000,duration,linear.getWayPointCount(),int(flip));
    return {geometry,{*entry,scan,*exit}};
  }
  throw std::runtime_error("Laser sweep planning failed: predicate="+failure);
}

// This context carries only small scalar messages; never share the cloud/action
// executor or do TF waits, serialization, or MoveIt calls inside its callback.
class LaserLineReceiver {
public:
  using Message=hb_robot_baumer::msg::BaumerMeasurement;
  using Clock=std::chrono::steady_clock;
  LaserLineReceiver(rclcpp::Node& owner,const LaserLineConfig& config):config_(config),receiver_(owner,"_laser") {
    subscription_=receiver_.node().create_subscription<Message>(config.topic,rclcpp::QoS(10).best_effort(),
        [this](Message::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);last_=msg;received_=Clock::now();
          if(!active_) return;
          if(samples_.size()==15000) {++dropped_;return;}
          samples_.push_back(*msg);
        });
    receiver_.start();
  }
  ~LaserLineReceiver(){receiver_.stop();}
  bool ready(const rclcpp::Time& now) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!last_||last_->header.stamp.sec<0||last_->header.stamp.nanosec>=1000000000u) return false;
    const double age=(now-rclcpp::Time(last_->header.stamp,now.get_clock_type())).seconds();
    return age>=-.005&&age<1.&&Clock::now()-received_<std::chrono::seconds(1)&&
        last_->measurement_type==6&&last_->measurement_name=="gap_width"&&last_->header.frame_id==config_.sensor_frame;
  }
  void begin(){std::lock_guard<std::mutex> lock(mutex_);samples_.clear();dropped_=0;active_=true;}
  void stop(){std::lock_guard<std::mutex> lock(mutex_);active_=false;}
  std::pair<std::vector<Message>,uint32_t> take() {
    std::lock_guard<std::mutex> lock(mutex_);active_=false;
    std::vector<Message> data;data.swap(samples_);return {std::move(data),dropped_};
  }
private:
  LaserLineConfig config_;
  std::mutex mutex_;
  Message::ConstSharedPtr last_;
  Clock::time_point received_{};
  bool active_=false;uint32_t dropped_=0;
  std::vector<Message> samples_;
  IsolatedCallbackNode receiver_;
  rclcpp::Subscription<Message>::SharedPtr subscription_;
};
} // namespace hb_robot_skills
