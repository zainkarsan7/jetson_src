#include "hb_robot_skills/cut_relocalizer.hpp"
#include "hb_robot_skills/local_cut_registration.hpp"
#include "hb_robot_skills/local_cut_capture.hpp"
#include "hb_robot_skills/kerf_observation.hpp"
#include "hb_robot_skills/motion/cut_inspection.hpp"
#include "hb_robot_skills/motion/exploration_planner.hpp"
#include "hb_robot_skills/motion/transit_planner.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"
#include "hb_robot_skills/workpiece_commit_validation.hpp"
#include <moveit/robot_state/conversions.h>
#include <moveit/kinematic_constraints/utils.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/features/normal_3d.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>
#include <limits>

namespace hb_robot_skills {
using namespace std::chrono_literals;
namespace {
template<class T> T parameter(const rclcpp::Node::SharedPtr& node,const std::string& name,T value) {
  if(!node->has_parameter(name)) node->declare_parameter<T>(name,value);
  return node->get_parameter(name).get_value<T>();
}
void check(const std::function<bool()>& canceled) {
  if (!rclcpp::ok() || (canceled && canceled())) throw std::runtime_error("Local cut canceled or authorization lost");
}
double jointMax(const moveit::core::RobotState& a, const moveit::core::RobotState& b,
                const moveit::core::JointModelGroup* group) {
  double d=0;
  for (const auto& name:group->getVariableNames())
    d=std::max(d,std::abs(a.getVariablePosition(name)-b.getVariablePosition(name)));
  return d;
}
hb_perception::PointCloud::Ptr voxel(const hb_perception::PointCloud::Ptr& input) {
  auto output=std::make_shared<hb_perception::PointCloud>();
  pcl::VoxelGrid<hb_perception::PointT> filter;
  filter.setInputCloud(input);filter.setLeafSize(0.002f,0.002f,0.002f);filter.filter(*output);
  return output;
}
} // namespace

CutRelocalizer::CutRelocalizer(const rclcpp::Node::SharedPtr& node, Group& group,
    double velocity, double acceleration):node_(node),group_(group),group_name_(group.getName()),
    velocity_(velocity),acceleration_(acceleration) {
  const auto positive=[&](const char* name,double value) {
    const double result=parameter<double>(node_,std::string("relocalization.")+name,value);
    if (!std::isfinite(result) || result<=0) throw std::invalid_argument(name);
    return result;
  };
  camera_=parameter<std::string>(node_,"relocalization.camera_link","camera_visor");
  attitude_frame_=parameter<std::string>(node_,"relocalization.platform_frame","HB_carriage");
  frame_=group_.getPlanningFrame();
  standoff_=positive("camera_standoff_m",0.30);
  station_radius_=positive("station_joint_radius_rad",1.0);
  adapt_radius_=positive("adaptation_joint_radius_rad",0.35);
  max_translation_=positive("max_translation_m",0.03);
  max_rotation_=positive("max_rotation_rad",0.08);
  max_rms_=positive("max_rms_m",0.004);
  correspondence_=positive("correspondence_distance_m",0.02);
  capture_timeout_=positive("capture_timeout_s",15.0);
  transit_budget_s_=positive("transit_planning_timeout_s",20.0);
  transit_planner_=std::make_unique<PrivateScenePlanner>(node_);
  capture_frames_=parameter<int>(node_,"relocalization.capture_frames",8);
  min_capture_frames_=parameter<int>(node_,"relocalization.min_capture_frames",std::min(3,capture_frames_));
  min_points_=parameter<int>(node_,"relocalization.min_points",100);
  axial_half_band_=positive("axial_half_band_m",0.05);
  reference_margin_=positive("reference_margin_m",0.015);
  observed_margin_=positive("observed_margin_m",max_translation_+0.02);
  if(capture_frames_<1 || capture_frames_>30 || min_capture_frames_<1 ||
      min_capture_frames_>capture_frames_ || min_points_<30 || min_points_>100000)
    throw std::invalid_argument("Invalid relocalization acquisition limits");
  const auto preview_qos=rclcpp::QoS(1).reliable().transient_local();
  for(const auto* name:{"reference_cloud","observed_cloud","fit_cloud","prior_cloud","aligned_cloud"})
    cloud_pubs_[name]=node_->create_publisher<sensor_msgs::msg::PointCloud2>(
        std::string("/cut_profile/relocalization/")+name,preview_qos);
  status_pub_=node_->create_publisher<std_msgs::msg::String>("/cut_profile/relocalization/status",preview_qos);
  use_attitude_=parameter<bool>(node_,"relocalization.use_attitude_prior",true);
  require_attitude_=parameter<bool>(node_,"relocalization.require_attitude_prior",false);
  tf_=std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  listener_=std::make_unique<tf2_ros::TransformListener>(*tf_);
  rgbd_=std::make_unique<hb_perception::CroppedRGBDAcquisition>(node_.get(),tf_.get(),frame_,
      hb_perception::CroppedRGBDAcquisition::Mode::CaptureWindow,
      parameter<std::string>(node_,"relocalization.rgbd_topic","/k4a/rgbd"));
  stability_=std::make_unique<PlatformSupervisionClient>(*node_);
  attitude_sub_=node_->create_subscription<geometry_msgs::msg::QuaternionStamped>(
      parameter<std::string>(node_,"relocalization.attitude_topic","/awp_attitude/imu_1/orientation"),
      rclcpp::SensorDataQoS().keep_last(1),[this](geometry_msgs::msg::QuaternionStamped::ConstSharedPtr msg) {
        if(msg->header.frame_id!=attitude_frame_ || msg->header.stamp.sec<0 ||
            msg->header.stamp.nanosec>=1000000000u) return;
        const auto& q=msg->quaternion;
        const double n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
        if(!std::isfinite(n) || std::abs(n-1)>1e-3) return;
        std::lock_guard<std::mutex> lock(attitude_mutex_);attitude_=*msg;
      });
}

void CutRelocalizer::publishStatus(const std::string& text) {
  std_msgs::msg::String message;message.data=text;status_pub_->publish(message);
}
void CutRelocalizer::publishCloud(const std::string& name,
    const hb_perception::PointCloud::ConstPtr& cloud,const rclcpp::Time& stamp) {
  // Limit diagnostic traffic only; registration always uses the full fit cloud.
  hb_perception::PointCloud display;
  constexpr size_t maximum=50000;
  const size_t stride=std::max(size_t(1),(cloud->size()+maximum-1)/maximum);
  display.reserve(std::min(maximum,cloud->size()));
  for(size_t i=0;i<cloud->size();i+=stride) {
    auto point=cloud->at(i);if(!pcl::isFinite(point)) continue;
    if(name=="reference_cloud") {point.r=40;point.g=160;point.b=255;}
    if(name=="prior_cloud") {point.r=255;point.g=150;point.b=20;}
    if(name=="aligned_cloud") {point.r=40;point.g=255;point.b=80;}
    if(name=="fit_cloud") {point.r=255;point.g=70;point.b=230;}
    display.push_back(point);
  }
  sensor_msgs::msg::PointCloud2 message;pcl::toROSMsg(display,message);
  message.header.frame_id=frame_;message.header.stamp=stamp;
  cloud_pubs_.at(name)->publish(message);
}

std::optional<geometry_msgs::msg::QuaternionStamped> CutRelocalizer::attitude() const {
  std::lock_guard<std::mutex> lock(attitude_mutex_);
  if(!attitude_) return {};
  const double age=(node_->now()-rclcpp::Time(attitude_->header.stamp)).seconds();
  return age>=-0.005 && age<=0.5 ? attitude_:std::nullopt;
}
void CutRelocalizer::rememberReference(const hb_robot_interfaces::msg::WorkpieceReference& reference) {
  const auto sample=attitude();
  std::lock_guard<std::mutex> lock(attitude_mutex_);
  const auto id=hb_robot_skills::workpiece::referenceId(reference);
  if(id==attitude_reference_id_) return;
  attitude_reference_id_=id;
  reference_attitude_=sample;
}
CutRelocalizer::State CutRelocalizer::first(const Plan& p) const {
  State state(group_.getRobotModel());moveit::core::robotStateMsgToRobotState(p.start_state_,state);
  const auto& t=p.trajectory_.joint_trajectory;
  if(t.points.empty() || t.points.front().positions.size()!=t.joint_names.size())
    throw std::runtime_error("Empty/malformed local trajectory");
  for(size_t j=0;j<t.joint_names.size();++j) state.setVariablePosition(t.joint_names[j],t.points.front().positions[j]);
  state.update();return state;
}
CutRelocalizer::State CutRelocalizer::last(const Plan& p) const {
  auto state=first(p);const auto& t=p.trajectory_.joint_trajectory;
  if(t.points.back().positions.size()!=t.joint_names.size()) throw std::runtime_error("Malformed trajectory end");
  for(size_t j=0;j<t.joint_names.size();++j) state.setVariablePosition(t.joint_names[j],t.points.back().positions[j]);
  state.update();return state;
}
CutRelocalizer::Plan CutRelocalizer::plan(const State& from,const State& to,
    const planning_scene::PlanningSceneConstPtr& scene,const std::string& planner,
    double velocity,double acceleration,const std::function<bool()>& canceled) {
  check(canceled);
  // In-process planning passes the private scene to the actual planning plugin.
  // MoveGroupInterface::plan() cannot silently substitute the monitored world.
  const std::string pipeline="pilz_industrial_motion_planner";
  auto& loaded=pipelines_[pipeline];
  if(!loaded) {
    loaded=std::make_shared<planning_pipeline::PlanningPipeline>(group_.getRobotModel(),node_,pipeline);
    loaded->displayComputedMotionPlans(false);
  }
  planning_interface::MotionPlanRequest request;
  request.group_name=group_name_;request.pipeline_id=pipeline;request.planner_id=planner;
  request.allowed_planning_time=3.0;request.num_planning_attempts=1;
  request.max_velocity_scaling_factor=velocity;request.max_acceleration_scaling_factor=acceleration;
  moveit::core::robotStateToRobotStateMsg(from,request.start_state);
  request.goal_constraints={kinematic_constraints::constructGoalConstraints(to,from.getJointModelGroup(group_name_))};
  planning_interface::MotionPlanResponse response;
  if(!loaded->generatePlan(scene,request,response) || response.error_code_.val!=moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
      !response.trajectory_ || response.trajectory_->empty()) throw std::runtime_error("Private-scene "+planner+" planning failed");
  check(canceled);
  Plan output;
  moveit::core::robotStateToRobotStateMsg(response.trajectory_->getFirstWayPoint(),output.start_state_);
  response.trajectory_->getRobotTrajectoryMsg(output.trajectory_);
  if(!scene->isPathValid(output.start_state_,output.trajectory_,group_name_)) throw std::runtime_error("Private-scene trajectory invalid");
  return output;
}
CutRelocalizer::Plan CutRelocalizer::transit(const State& a,const State& b,
    const planning_scene::PlanningSceneConstPtr& scene,const std::function<bool()>& canceled) {
  check(canceled);
  if(jointMax(a,b,a.getJointModelGroup(group_name_))<1e-6) {
    if(scene->isStateColliding(a,group_name_)) throw std::runtime_error("Station hold is colliding");
    Plan hold;moveit::core::robotStateToRobotStateMsg(a,hold.start_state_);
    hold.trajectory_.joint_trajectory.joint_names=a.getJointModelGroup(group_name_)->getVariableNames();
    trajectory_msgs::msg::JointTrajectoryPoint point;
    a.copyJointGroupPositions(group_name_,point.positions);
    hold.trajectory_.joint_trajectory.points.push_back(point);
    return hold;
  }
  motion::TransitPlannerOptions options;
  options.velocity_scaling=velocity_;options.acceleration_scaling=acceleration_;
  options.guide_link=group_.getEndEffectorLink();options.scene=scene;
  const auto* jmg=a.getJointModelGroup(group_name_);
  auto home=a;home.setToDefaultValues(jmg,"inspection_home");
  home.copyJointGroupPositions(jmg,options.home_joints);
  options.guided_joint_limits_rad.assign(jmg->getVariableCount(),1.25);
  options.request_plan=[&](auto& group,auto& output) {
    check(canceled);
    const auto result=transit_planner_->plan(group,output,scene);
    check(canceled);return result;
  };
  motion::PlanningBudget budget(transit_budget_s_,canceled);
  motion::PlanningBudgetScope scope(budget);
  auto result=motion::planTransit(group_,node_->get_logger(),a,b,options);
  if(!result) throw std::runtime_error("No checked private-scene transit");
  return *result;
}
bool CutRelocalizer::pathValid(const Plan& p,const planning_scene::PlanningSceneConstPtr& baseline,
    const CutLocalContext& c,bool conservative) const {
  const auto local=localCutScene(baseline,c);
  if(!local->isPathValid(p.start_state_,p.trajectory_,group_name_)) return false;
  return !conservative || localCutScene(baseline,CutLocalContext{})->isPathValid(p.start_state_,p.trajectory_,group_name_);
}

CutRelocalizer::StationPlan CutRelocalizer::planStation(const motion::ExecutableCut& cut,
    const hb_perception::ProfileModel& geometry,const hb_robot_interfaces::msg::ProfileEstimate& estimate,
    const hb_robot::recovery::State& baseline,const std::string& cut_id,const std::string& plan_id,
    const planning_scene::PlanningSceneConstPtr& scene,const std::function<bool()>& canceled) {
  check(canceled);
  auto calibration=rgbd_->acquireAfter(node_->now(),3s);
  if(!calibration || !calibration->rgb_camera_info) throw std::runtime_error("No RGB-D calibration for local station planning");
  const auto& info=*calibration->rgb_camera_info;
  const auto optical=info.header.frame_id;
  const Eigen::Isometry3d link_from_optical=tf2::transformToEigen(tf_->lookupTransform(camera_,optical,
      calibration->stamp,rclcpp::Duration::from_seconds(1.0)));
  const auto entry=first(cut.process.approach), exit=last(cut.process.retract), home=first(cut.transit_in);
  const auto* jmg=home.getJointModelGroup(group_name_);
  const auto& names=jmg->getDefaultStateNames();
  if(std::find(names.begin(),names.end(),"inspection_home")==names.end())
    throw std::runtime_error("inspection_home is missing from the SRDF");
  auto expected_home=home;expected_home.setToDefaultValues(jmg,"inspection_home");expected_home.update();
  if(jointMax(home,expected_home,jmg)>1e-5)
    throw std::runtime_error("Shared station planning requires the independent inspection_home baseline");
  auto feature=geometry;
  feature.cut_features.erase(std::remove_if(feature.cut_features.begin(),feature.cut_features.end(),
      [&](const auto& f){return f.name!=cut.name;}),feature.cut_features.end());
  Eigen::Isometry3d world_from_cut;tf2::fromMsg(estimate.pose,world_from_cut);
  const auto stations=motion::inspectionStations(feature,world_from_cut,0.025,standoff_,
      (home.getGlobalLinkTransform(camera_)*link_from_optical).linear(),true);
  if(stations.size()!=1) throw std::runtime_error("Expected exactly one feature inspection station");
  motion::ExplorationRequest request;
  request.pos_tol=0.025;request.roll_tol=1.57;request.num_candidates=32;request.ik_timeout=0.05;
  request.joint_delta=station_radius_;request.link_from_view=link_from_optical;
  request.roll_axis=Eigen::Vector3d::UnitZ();
  motion::ExplorationPlanner explorer(group_.getRobotModel(),group_name_,camera_);
  const auto sampled=explorer.sampleViews({entry,exit},stations.front().camera_poses.front(),request,scene,6,
      [&](const Eigen::Isometry3d& pose) {
        const Eigen::Vector3d p=pose.inverse()*stations.front().target;
        if(p.z()<=0.05) return false;
        const double u=info.k[0]*p.x()/p.z()+info.k[2],v=info.k[4]*p.y()/p.z()+info.k[5];
        return u>=4 && v>=4 && u+4<info.width && v+4<info.height;
      },canceled);
  for(const auto& view:sampled.views) {
    check(canceled);
    if(jointMax(view.robot_state,entry,jmg)>station_radius_ || jointMax(view.robot_state,exit,jmg)>station_radius_) continue;
    try {
      StationPlan result;
      result.to_station=transit(home,view.robot_state,scene,canceled);
      result.station_to_entry=transit(view.robot_state,entry,scene,canceled);
      result.exit_to_station=transit(exit,view.robot_state,scene,canceled);
      const auto to_home=transit(view.robot_state,home,scene,canceled);
      auto& c=result.context;
      c.header.frame_id=frame_;c.header.stamp=node_->now();c.source_plan_id=plan_id;
      c.context_id=plan_id+"/station";c.cut_id=cut_id;c.feature_id=cut.name;c.baseline=baseline;
      c.estimate=estimate;c.camera_link=camera_;c.optical_frame=optical;c.correction.rotation.w=1;
      c.station.name=jmg->getVariableNames();view.robot_state.copyJointGroupPositions(jmg,c.station.position);
      c.optical_pose=tf2::toMsg(view.robot_state.getGlobalLinkTransform(camera_)*link_from_optical);
      c.home_start=to_home.start_state_;c.home_trajectory=to_home.trajectory_;
      {
        std::lock_guard<std::mutex> lock(attitude_mutex_);
        if(attitude_reference_id_==baseline.scene_id) result.baseline_attitude=reference_attitude_;
      }
      RCLCPP_INFO(node_->get_logger(),"[CUT STATION] feature=%s context=%s entry_dq=%.3f exit_dq=%.3f attitude_baseline=%d",
          cut.name.c_str(),c.context_id.c_str(),jointMax(view.robot_state,entry,jmg),jointMax(view.robot_state,exit,jmg),bool(result.baseline_attitude));
      return result;
    } catch(const std::exception& error) { check(canceled);RCLCPP_WARN(node_->get_logger(),"[CUT STATION] candidate rejected: %s",error.what()); }
  }
  throw std::runtime_error("No nearby inspection station with checked home/cut connections");
}

CutLocalContext CutRelocalizer::measure(const StationPlan& station,
    const hb_robot_interfaces::msg::WorkpieceReference& reference,const hb_perception::ProfileModel& geometry,
    const std::function<bool()>& canceled) {
  auto context=station.context;
  const auto empty=std::make_shared<hb_perception::PointCloud>();
  for(const auto& entry:cloud_pubs_) publishCloud(entry.first,empty,node_->now());
  publishStatus("BEGIN feature="+context.feature_id+" plan="+context.source_plan_id+" accepted=0");
  if(!stability_->waitForStable(10s,canceled)) throw std::runtime_error("Platform not settled for local measurement");
  if(reference.cloud.header.frame_id!=frame_ || reference.estimate.header.frame_id!=frame_ ||
      workpiece::referenceId(reference)!=context.baseline.scene_id)
    throw std::runtime_error("Local reference identity/frame mismatch");
  Eigen::Isometry3d correction=Eigen::Isometry3d::Identity();
  const auto current_attitude=attitude();
  if(use_attitude_ && station.baseline_attitude && current_attitude) {
    const auto quaternion=[](const auto& q){return Eigen::Quaterniond(q.w,q.x,q.y,q.z);};
    const Eigen::Isometry3d planning_from_platform=tf2::transformToEigen(tf_->lookupTransform(frame_,attitude_frame_,
        tf2::TimePointZero));
    correction.linear()=local_registration::attitudePrior(quaternion(station.baseline_attitude->quaternion),
        quaternion(current_attitude->quaternion),planning_from_platform.linear());
    // A zero-translation initial guess is expressed in physical-platform axes.
    // Convert its origin as well as its basis into the planning frame. This is
    // a coordinate conversion, not an estimate of the platform's bending pivot.
    correction.translation()=planning_from_platform.translation()-
        correction.linear()*planning_from_platform.translation();
    context.attitude_prior_used=true;
  } else if(require_attitude_) throw std::runtime_error("Fresh reference/station attitude prior unavailable");
  // Zero translation is an INITIAL GUESS, never a known bending pivot. ICP may
  // update observable translation; unobservable directions remain explicitly reported.
  if(Eigen::AngleAxisd(correction.linear()).angle()>max_rotation_) throw std::runtime_error("Attitude change exceeds local rotation bound");
  const auto selected=std::find_if(geometry.cut_features.begin(),geometry.cut_features.end(),
      [&](const auto& f){return f.name==context.feature_id;});
  if(selected==geometry.cut_features.end()) throw std::runtime_error("Local feature missing");
  Eigen::Isometry3d nominal;tf2::fromMsg(context.estimate.pose,nominal);
  const Eigen::Vector2d a=selected->start.cast<double>(),b=selected->end.cast<double>();
  const LocalFeaturePatch patch(a,b,axial_half_band_);
  const Eigen::Isometry3d nominal_from_world=nominal.inverse();
  const Eigen::Isometry3d prior_local_from_world=(correction*nominal).inverse();
  const auto transformed=[&](const hb_perception::PointCloud::ConstPtr& cloud,const Eigen::Isometry3d& pose) {
    auto output=std::make_shared<hb_perception::PointCloud>();
    const Eigen::Matrix4f matrix=pose.matrix().cast<float>();
    pcl::transformPointCloud(*cloud,*output,matrix);return output;
  };
  auto source=std::make_shared<hb_perception::PointCloud>();
  if(static_cast<uint64_t>(reference.cloud.width)*reference.cloud.height>2000000 ||
      static_cast<uint64_t>(reference.cloud.row_step)*reference.cloud.height>reference.cloud.data.size())
    throw std::runtime_error("Invalid/oversized reference cloud");
  hb_perception::PointCloud ref;pcl::fromROSMsg(reference.cloud,ref);
  for(auto p:ref) {
    if(!pcl::isFinite(p)) continue;
    const Eigen::Vector3d local=nominal_from_world*p.getVector3fMap().cast<double>();
    if(!patch.contains(local,reference_margin_)) continue;
    // Use the reference to select the visible feature/extrusion band, but anchor
    // its samples to the modeled feature surface. Registering the old raw cloud
    // unchanged would preserve any existing profile-fit error in surface depth.
    p.getVector3fMap()=(nominal*patch.project(local)).cast<float>();
    source->push_back(p);
  }
  const size_t reference_patch_points=source->size();
  source=voxel(source);
  publishCloud("reference_cloud",source,node_->now());
  publishCloud("prior_cloud",transformed(source,correction),node_->now());
  auto target=std::make_shared<hb_perception::PointCloud>();
  hb_perception::PointCloud::Ptr last_raw;
  Eigen::Isometry3d last_camera=Eigen::Isometry3d::Identity();
  auto boundary=node_->now();
  const auto began=std::chrono::steady_clock::now();
  const auto deadline=began+std::chrono::duration<double>(capture_timeout_);
  const auto before_rx=rgbd_->diagnostics();
  int frames=0,acquire_timeouts=0;size_t raw_points=0;
  double acquisition_ms=0,processing_ms=0;
  while(frames<capture_frames_ && std::chrono::steady_clock::now()<deadline) {
    check(canceled);
    if(!stability_->stable()) throw std::runtime_error("Platform moved during local acquisition");
    const auto acquisition_start=std::chrono::steady_clock::now();
    auto observation=rgbd_->acquireAfter(boundary,500ms);
    const auto processing_start=std::chrono::steady_clock::now();
    acquisition_ms+=std::chrono::duration<double,std::milli>(processing_start-acquisition_start).count();
    if(!observation) {++acquire_timeouts;continue;}
    boundary=observation->stamp;
    if(!observation->rgb_camera_info || observation->rgb_camera_info->header.frame_id!=context.optical_frame ||
        observation->camera_pose.header.frame_id!=frame_) throw std::runtime_error("Local camera frame changed");
    const auto raw=kerfObservationCloud(*observation,1.2);
    raw_points+=raw->size();
    const Eigen::Isometry3d camera=tf2::transformToEigen(observation->camera_pose);
    Eigen::Isometry3d expected;tf2::fromMsg(context.optical_pose,expected);
    if((camera.translation()-expected.translation()).norm()>0.02 ||
        Eigen::AngleAxisd(camera.linear().transpose()*expected.linear()).angle()>0.05)
      throw std::runtime_error("Robot left the stored inspection station");
    const Eigen::Isometry3d local_from_camera=prior_local_from_world*camera;
    for(auto p:*raw) {
      if(!pcl::isFinite(p)) continue;
      const Eigen::Vector3d point=p.getVector3fMap().cast<double>();
      if(!patch.contains(local_from_camera*point,observed_margin_)) continue;
      p.getVector3fMap()=(camera*point).cast<float>();target->push_back(p);
    }
    if(target->size()>2000000) throw std::runtime_error("Local point budget exceeded");
    ++frames;
    last_raw=raw;last_camera=camera;
    processing_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-processing_start).count();
  }
  const size_t observed_patch_points=target->size();
  target=voxel(target);
  // Publish the camera observation independently of the fitting crop. An empty
  // fit cloud must not hide a real surface lying just outside that crop.
  if(last_raw) publishCloud("observed_cloud",transformed(voxel(last_raw),last_camera),boundary);
  publishCloud("fit_cloud",target,boundary);
  const LocalCaptureCoverage coverage{frames,capture_frames_,min_capture_frames_,source->size(),target->size(),size_t(min_points_)};
  const auto rx=rgbd_->diagnostics();
  std::ostringstream capture_detail;
  capture_detail << "feature=" << context.feature_id << " plan=" << context.source_plan_id << " " << coverage.detail()
      << " reference_patch_raw=" << reference_patch_points << " observed_patch_raw=" << observed_patch_points
      << " raw_depth_points=" << raw_points << " acquire_timeouts=" << acquire_timeouts
      << " acquisition_ms=" << acquisition_ms << " processing_ms=" << processing_ms
      << " elapsed_ms=" << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count()
      << " limit_s=" << capture_timeout_ << " axial_half_band_m=" << axial_half_band_
      << " feature_length_m=" << (b-a).norm() << " normalized_extent=[-0.15,1.15]"
      << " reference_margin_m=" << reference_margin_ << " observed_margin_m=" << observed_margin_
      << " voxel_m=0.002 rx_frames=" << rx.received-before_rx.received << " resolved=" << rx.resolved-before_rx.resolved
      << " invalid=" << rx.invalid-before_rx.invalid << " tf_failures=" << rx.tf_failures-before_rx.tf_failures
      << " matched_publishers=" << rx.matched_publishers;
  const auto failed=coverage.failedGates();
  if(!failed.empty()) {
    const auto reason="Local capture rejected: failed="+failed+"; "+capture_detail.str();
    publishStatus("REJECTED accepted=0 "+reason);
    RCLCPP_ERROR(node_->get_logger(),"[CUT LOCAL CAPTURE] %s",reason.c_str());
    throw std::runtime_error(reason);
  }
  publishStatus("CAPTURE_READY accepted=0 "+capture_detail.str());
  RCLCPP_INFO(node_->get_logger(),"[CUT LOCAL CAPTURE] %s",capture_detail.str().c_str());
  if(frames<capture_frames_) RCLCPP_WARN(node_->get_logger(),
      "[CUT LOCAL CAPTURE] partial frame batch accepted: %d/%d preferred, minimum=%d; ICP quality gates still apply",
      frames,capture_frames_,min_capture_frames_);
  pcl::NormalEstimation<hb_perception::PointT,pcl::Normal> normals;
  normals.setInputCloud(target);normals.setKSearch(15);
  pcl::PointCloud<pcl::Normal> normal;normals.compute(normal);
  pcl::KdTreeFLANN<hb_perception::PointT> tree;tree.setInputCloud(target);
  std::vector<int> index(1);std::vector<float> distance(1);
  double rms=0,overlap=0;unsigned rank=0;
  const auto fit_failure=[&](const std::string& reason,size_t matched) {
    std::ostringstream detail;
    detail << "Local fit rejected: failed=" << reason << " feature=" << context.feature_id
        << " matched=" << matched << " min_matches=" << min_points_ << " source_voxels=" << source->size()
        << " observed_voxels=" << target->size() << " correspondence_limit_m=" << correspondence_
        << " rank=" << rank << " min_rank=3 rms_m=" << rms << " rms_limit_m=" << max_rms_
        << " overlap=" << overlap << " min_overlap=0.5 displacement_m="
        << (correction*nominal.translation()-nominal.translation()).norm() << " displacement_limit_m=" << max_translation_
        << " rotation_rad=" << Eigen::AngleAxisd(correction.linear()).angle() << " rotation_limit_rad=" << max_rotation_;
    publishCloud("aligned_cloud",transformed(source,correction),boundary);
    publishStatus("FIT_REJECTED accepted=0 "+detail.str());
    RCLCPP_ERROR(node_->get_logger(),"[CUT LOCAL FIT] %s",detail.str().c_str());
    return std::runtime_error(detail.str());
  };
  for(int iteration=0;iteration<30;++iteration) {
    check(canceled);
    local_registration::Matrix6 h=local_registration::Matrix6::Zero();
    local_registration::Vector6 gradient=local_registration::Vector6::Zero();
    const Eigen::Vector3d center=correction*nominal.translation();
    double sum=0;size_t matched=0;
    for(const auto& p:*source) {
      const Eigen::Vector3d x=correction*p.getVector3fMap().cast<double>();
      hb_perception::PointT query;query.getVector3fMap()=x.cast<float>();
      if(tree.nearestKSearch(query,1,index,distance)!=1 || distance[0]>correspondence_*correspondence_) continue;
      const auto& nn=normal[index[0]];
      Eigen::Vector3d n(nn.normal_x,nn.normal_y,nn.normal_z);
      if(!n.allFinite() || n.norm()<0.5) continue;
      n.normalize();const Eigen::Vector3d y=target->at(index[0]).getVector3fMap().cast<double>();
      const double residual=n.dot(x-y),weight=std::min(1.0,0.003/std::max(1e-9,std::abs(residual)));
      local_registration::Vector6 j;j.head<3>()=n;j.tail<3>()=(x-center).cross(n)/0.1;
      h.noalias()+=weight*j*j.transpose();gradient.noalias()+=weight*j*residual;
      sum+=residual*residual;++matched;
    }
    if(matched<size_t(min_points_)) throw fit_failure("correspondence_count",matched);
    rms=std::sqrt(sum/matched);overlap=double(matched)/source->size();
    const auto step=local_registration::observableStep(h,gradient);rank=step.rank;
    if(rank<3) throw fit_failure("observable_rank",matched);
    const Eigen::Vector3d rotation=step.delta.tail<3>()/0.1;
    Eigen::Isometry3d update=Eigen::Isometry3d::Identity();
    if(rotation.norm()>1e-12) update.linear()=Eigen::AngleAxisd(rotation.norm(),rotation.normalized()).toRotationMatrix();
    update.translation()=center+step.delta.head<3>()-update.linear()*center;
    correction=update*correction;
    if((correction*nominal.translation()-nominal.translation()).norm()>max_translation_ ||
        Eigen::AngleAxisd(correction.linear()).angle()>max_rotation_) throw fit_failure("correction_bounds",matched);
    if(step.delta.norm()<1e-5) break;
  }
  // Evaluate the FINAL transform, not the residual preceding the last update.
  double final_sum=0;size_t final_matches=0;
  for(const auto& p:*source) {
    const Eigen::Vector3d x=correction*p.getVector3fMap().cast<double>();
    hb_perception::PointT query;query.getVector3fMap()=x.cast<float>();
    if(tree.nearestKSearch(query,1,index,distance)!=1 || distance[0]>correspondence_*correspondence_) continue;
    const auto& nn=normal[index[0]];
    Eigen::Vector3d n(nn.normal_x,nn.normal_y,nn.normal_z);
    if(!n.allFinite() || n.norm()<0.5) continue;
    const double residual=n.normalized().dot(x-target->at(index[0]).getVector3fMap().cast<double>());
    final_sum+=residual*residual;++final_matches;
  }
  rms=final_matches ? std::sqrt(final_sum/final_matches) : std::numeric_limits<double>::infinity();
  overlap=double(final_matches)/source->size();
  if(final_matches<size_t(min_points_)) throw fit_failure("final_correspondence_count",final_matches);
  if(rms>max_rms_) throw fit_failure("final_rms",final_matches);
  if(overlap<0.5) throw fit_failure("final_overlap",final_matches);
  context.context_id=context.source_plan_id+"/local_"+std::to_string(node_->now().nanoseconds());
  context.header.stamp=node_->now();context.localized=true;context.observable_rank=rank;
  context.rms_m=rms;context.overlap=overlap;context.correction=tf2::eigenToTransform(correction).transform;
  context.estimate.pose=tf2::toMsg(correction*nominal);
  publishCloud("aligned_cloud",transformed(source,correction),boundary);
  std::ostringstream accepted;
  accepted << "ACCEPTED accepted=1 feature=" << context.feature_id << " context=" << context.context_id
      << " rank=" << rank << " rms_m=" << rms << " overlap=" << overlap << " " << coverage.detail();
  publishStatus(accepted.str());
  RCLCPP_INFO(node_->get_logger(),"[CUT LOCAL FIT] feature=%s context=%s frames=%d prior=%d rank=%u/6 rms_mm=%.3f overlap=%.3f displacement_mm=%.3f rotation_deg=%.3f; weak directions retain prior",
      context.feature_id.c_str(),context.context_id.c_str(),frames,context.attitude_prior_used,rank,rms*1000,overlap,
      (correction*nominal.translation()-nominal.translation()).norm()*1000,Eigen::AngleAxisd(correction.linear()).angle()*180/M_PI);
  return context;
}

motion::ExecutableCut CutRelocalizer::adapt(const motion::ExecutableCut& nominal,const CutLocalContext& c,
    const planning_scene::PlanningSceneConstPtr& baseline,const std::function<bool()>& canceled) {
  auto result=nominal;
  const auto scene=localCutScene(baseline,c);
  const auto correction=localCorrection(c);
  const auto* jmg=group_.getRobotModel()->getJointModelGroup(group_name_);
  const auto shifted=[&](const State& seed) {
    auto state=seed;
    const Eigen::Isometry3d target=correction*seed.getGlobalLinkTransform(group_.getEndEffectorLink());
    // The caller sets the group's end effector to the calibrated torch link.
    if(!state.setFromIK(jmg,target,group_.getEndEffectorLink(),0.1) ||
        jointMax(state,seed,jmg)>adapt_radius_ || !state.satisfiesBounds() || scene->isStateColliding(state,group_name_))
      throw std::runtime_error("Adjusted cut leaves original IK branch or collides");
    state.update();return state;
  };
  const auto entry=shifted(first(nominal.process.approach));
  const auto start=shifted(last(nominal.process.approach));
  const auto end=shifted(last(nominal.process.cut));
  const auto exit=shifted(last(nominal.process.retract));
  auto station=first(nominal.transit_in);
  if(c.station.name.size()!=c.station.position.size()) throw std::runtime_error("Malformed station");
  for(size_t i=0;i<c.station.name.size();++i) station.setVariablePosition(c.station.name[i],c.station.position[i]);
  station.update();
  result.transit_in=transit(station,entry,scene,canceled);
  result.process.approach=plan(entry,start,scene,"LIN",nominal.parameters.approach_vel_m_s,0.1,canceled);
  result.process.cut=plan(start,end,scene,"LIN",nominal.parameters.cut_speed_m_s,0.1,canceled);
  result.process.retract=plan(end,exit,scene,"LIN",nominal.parameters.retract_vel_m_s,0.1,canceled);
  result.transit_out=transit(exit,station,scene,canceled);
  // Verify branch proximity over EVERY generated waypoint, including the short
  // station edges; a planner may not take an unseen detour between close ends.
  for(const auto* p:{&result.transit_in,&result.process.approach,&result.process.cut,&result.process.retract,&*result.transit_out}) {
    auto state=first(*p);
    for(const auto& point:p->trajectory_.joint_trajectory.points) {
      for(size_t j=0;j<p->trajectory_.joint_trajectory.joint_names.size();++j)
        state.setVariablePosition(p->trajectory_.joint_trajectory.joint_names[j],point.positions[j]);
      if(jointMax(state,station,jmg)>station_radius_+adapt_radius_)
        throw std::runtime_error("Adapted path leaves station configuration neighbourhood");
    }
  }
  // Each process phase must stay near its original joint path, not merely near
  // the station. This rejects a branch excursion with deceptively close ends.
  for(const auto& pair:std::vector<std::pair<const Plan*,const Plan*>>{
      {&result.process.approach,&nominal.process.approach},
      {&result.process.cut,&nominal.process.cut},
      {&result.process.retract,&nominal.process.retract}}) {
    const auto& before=pair.second->trajectory_.joint_trajectory;
    const auto& after=pair.first->trajectory_.joint_trajectory;
    if(before.joint_names!=after.joint_names) throw std::runtime_error("Adapted joint ordering changed");
    for(const auto& q:after.points) {
      double nearest=std::numeric_limits<double>::infinity();
      for(const auto& old:before.points) {
        double distance=0;
        for(size_t j=0;j<q.positions.size();++j) distance=std::max(distance,std::abs(q.positions[j]-old.positions[j]));
        nearest=std::min(nearest,distance);
      }
      if(nearest>adapt_radius_) throw std::runtime_error("Adjusted process leaves original joint path neighbourhood");
    }
  }
  return result;
}
} // namespace hb_robot_skills
