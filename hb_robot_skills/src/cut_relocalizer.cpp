#include <map>
#include <sstream>
#include "hb_robot_skills/inspection_home.hpp"
#include "hb_robot_skills/cut_transit_parameters.hpp"
#include "hb_robot_skills/laser_line_parameters.hpp"
#include "hb_robot_skills/cut_relocalizer.hpp"
#include "hb_robot_skills/motion/residual_trajectory.hpp"
#include "hb_robot_skills/laser_line_inspection.hpp"
#include "hb_robot_skills/local_cut_registration.hpp"
#include "hb_robot_skills/local_model_registration.hpp"
#include "hb_robot_skills/motion/trajectory_splice.hpp"
#include "hb_robot_skills/motion/stored_route_endpoints.hpp"
#include "hb_robot_skills/local_cut_capture.hpp"
#include "hb_robot_skills/inspection_station_view.hpp"
#include "hb_robot_perception/rgbd_projection.hpp"
#include "hb_robot_skills/kerf_observation.hpp"
#include "hb_robot_skills/motion/cut_inspection.hpp"
#include "hb_robot_skills/motion/exploration_planner.hpp"
#include "hb_robot_skills/motion/transit_planner.hpp"
#include "hb_robot_skills/motion/checked_joint_path.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"
#include "hb_robot_skills/motion/stationary_state.hpp"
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
CutRelocalizer::Plan joinStationPlans(const CutRelocalizer::Plan& a,const CutRelocalizer::Plan& b) {
  auto out=a;out.trajectory_=motion::spliceStoppedTrajectories(a.trajectory_,b.trajectory_);return out;
}
} // namespace

CutRelocalizer::CutRelocalizer(const rclcpp::Node::SharedPtr& node, Group& group,
    double velocity, double acceleration,std::optional<PlanningInputs> planning_inputs):
    planning_inputs_(std::move(planning_inputs)),node_(node),group_(group),group_name_(group.getName()),
    velocity_(velocity),acceleration_(acceleration) {
  const auto transit_parameters=cutTransitSearchParameters(*node_);
  RCLCPP_INFO(node_->get_logger(),"[TRANSIT CLEARANCE] workpiece_mm=%.1f scope=transits_only process_geometry=unchanged",
      transit_parameters.workpiece_clearance_m*1000.);
  inspection_home_state_ = inspectionHomeParameter(*node_);
  validateInspectionHome(group_.getRobotModel(), group_name_, inspection_home_state_);
  const auto measurement=parameter<std::string>(node_,"measurement_strategy","rgbd");
  if(measurement!="rgbd"&&measurement!="laser_line") throw std::invalid_argument("Invalid measurement_strategy");
  laser_required_=measurement=="laser_line";
  laser_planning_budget_s_=parameter<double>(node_,"relocalization.station_laser_planning_timeout_s",20.);
  if(!std::isfinite(laser_planning_budget_s_)||laser_planning_budget_s_<=0||laser_planning_budget_s_>120.)
    throw std::invalid_argument("Invalid station_laser_planning_timeout_s");
  if(laser_required_) {
    if(!parameter<bool>(node_,"laser_line.mount_calibrated",false))
      throw std::invalid_argument("Coupled station planning requires laser_line.mount_calibrated");
    laser_config_=std::make_unique<LaserLineConfig>(laserPlanningParameters(*node_));
    if(!group_.getRobotModel()->hasLinkModel(laser_config_->sensor_frame))
      throw std::invalid_argument("Coupled station planning sensor frame missing");
    laser_route_pub_=node_->create_publisher<hb_robot_interfaces::msg::InspectionLaserRoute>(
        "/cut_profile/inspection_laser_route",rclcpp::QoS(16).reliable().transient_local());
  }
  RCLCPP_INFO(node_->get_logger(),"[CUT STATION REQUIREMENTS] measurement_strategy=%s camera=frontal laser_preflight=%d",
      measurement.c_str(),int(laser_required_));
  const auto positive=[&](const char* name,double value) {
    const double result=parameter<double>(node_,std::string("relocalization.")+name,value);
    if (!std::isfinite(result) || result<=0) throw std::invalid_argument(name);
    return result;
  };
  registration_strategy_=parameter<std::string>(node_,"relocalization.registration_strategy","model_surfaces");
  local_registration::registrationStrategy(registration_strategy_);
  model_spacing_=positive("model_sample_spacing_m",0.002);
  adjoining_extent_=positive("model_adjoining_extent_m",0.015);
  model_normal_angle_=positive("model_normal_angle_rad",0.60);
  model_min_unique_=parameter<int>(node_,"relocalization.model_min_unique_matches",12);
  if(model_spacing_<.001 || model_spacing_>.01 || adjoining_extent_>.05 ||
      model_normal_angle_>=1.0 || model_min_unique_<6)
    throw std::invalid_argument("Invalid model registration settings");
  RCLCPP_INFO(node_->get_logger(),"[RELOCALIZE STRATEGY] strategy=%s sample_mm=%.1f adjoining_mm=%.1f; physical surfaces only, no axial crop-edge constraints",
      registration_strategy_.c_str(),1000*model_spacing_,1000*adjoining_extent_);
  camera_=parameter<std::string>(node_,"relocalization.camera_link","camera_visor");
  attitude_frame_=parameter<std::string>(node_,"relocalization.platform_frame","HB_carriage");
  frame_=group_.getPlanningFrame();
  standoff_=positive("camera_standoff_m",0.30);
  station_radius_=positive("station_joint_radius_rad",2.5);
  RCLCPP_INFO(node_->get_logger(),"[CUT STATION BOUNDARY POLICY] cut_joint_envelope_rad=%.3f stationary_seed_dynamics=zero laser_sweep_dynamics=retained; collision_and_adjacent_step_checks=unchanged",
      station_radius_);
  adapt_radius_=positive("adaptation_joint_radius_rad",0.35);
  max_translation_=positive("max_translation_m",0.03);
  max_rotation_=positive("max_rotation_rad",0.08);
  max_rms_=positive("max_rms_m",0.004);
  correspondence_=positive("correspondence_distance_m",0.02);
  // Zero follows InspectProfile: integrate the requested number of frames,
  // retrying sparse camera delivery until cancellation. A positive value is an
  // explicit opt-in to the old bounded/partial-batch acquisition policy.
  capture_timeout_=parameter<double>(node_,"relocalization.capture_timeout_s",0.0);
  if(!std::isfinite(capture_timeout_) || capture_timeout_<0)
    throw std::invalid_argument("capture_timeout_s must be finite and nonnegative");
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
  for(const auto* name:{"reference_cloud","observed_cloud","fit_cloud","prior_cloud","aligned_cloud","model_side_cloud","matched_side_cloud"})
    cloud_pubs_[name]=node_->create_publisher<sensor_msgs::msg::PointCloud2>(
        std::string("/cut_profile/relocalization/")+name,preview_qos);
  status_pub_=node_->create_publisher<std_msgs::msg::String>("/cut_profile/relocalization/status",preview_qos);
  use_attitude_=parameter<bool>(node_,"relocalization.use_attitude_prior",true);
  require_attitude_=parameter<bool>(node_,"relocalization.require_attitude_prior",false);
  correction_mode_=local_registration::correctionMode(
      parameter<int>(node_,"relocalization.correction_mode",1));
  if(node_->has_parameter("relocalization.depth_only"))
    RCLCPP_WARN(node_->get_logger(),"relocalization.depth_only is obsolete and ignored; use relocalization.correction_mode=0/1/2");
  RCLCPP_INFO(node_->get_logger(),"[RELOCALIZE MODE] correction_mode=%d mode=%s rotation=%s attitude_prior=%s",
      static_cast<int>(correction_mode_),local_registration::correctionModeName(correction_mode_),
      local_registration::allowsRotation(correction_mode_)?"ICP":"locked",
      local_registration::allowsRotation(correction_mode_)?(use_attitude_?"enabled":"disabled"):"disabled for locked rotation");
  if(planning_inputs_) {
    const auto& input=*planning_inputs_;
    if(!input.camera_info.width || !input.camera_info.height || input.camera_info.header.frame_id.empty() ||
       !input.link_from_optical.matrix().allFinite() ||
       !(input.link_from_optical.linear().transpose()*input.link_from_optical.linear()).isApprox(Eigen::Matrix3d::Identity(),1e-6) ||
       std::abs(input.link_from_optical.linear().determinant()-1.)>1e-6)
      throw std::invalid_argument("Invalid offline planning calibration");
    hb_perception::RawCameraProjection checked_projection(input.camera_info);
    RCLCPP_INFO(node_->get_logger(),"[CUT STATION OFFLINE] fixed calibration; acquisition and platform receivers absent");
    return;
  }
  tf_=std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  listener_=std::make_unique<tf2_ros::TransformListener>(*tf_);
  rgbd_=std::make_unique<hb_perception::CroppedRGBDAcquisition>(node_.get(),tf_.get(),frame_,
      hb_perception::CroppedRGBDAcquisition::Mode::CaptureWindow,
      parameter<std::string>(node_,"relocalization.rgbd_topic","/k4a/rgbd"));
  platform_receiver_=std::make_unique<IsolatedCallbackNode>(*node_,"_relocalization_platform");
  platform_monitor_=std::make_unique<StationaryPlatformMonitor>(platform_receiver_->node());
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
  platform_receiver_->start();
  RCLCPP_INFO(node_->get_logger(),"[RELOCALIZE PLATFORM] isolated receiver=%s receive_limit_ms=750; stationary gaps retry acquisition; motion watchdogs unchanged",
      platform_receiver_->node().get_fully_qualified_name());
}

CutRelocalizer::~CutRelocalizer() {
  // Stop callbacks before their monitor and mutex are destroyed.
  if(platform_receiver_) platform_receiver_->stop();
}

CutRelocalizer::MeasurementToken CutRelocalizer::stationarySession() const {
  if(!platform_monitor_) throw std::logic_error("Offline planner cannot acquire observations");
  return platform_monitor_->snapshot().token;
}

void CutRelocalizer::checkStationarySupervision(const MeasurementToken& token,const char* stage) const {
  if(!platform_monitor_) throw std::logic_error("Offline planner cannot acquire observations");
  StationaryPlatformHistory::check(token,platform_monitor_->snapshot(),stage);
}

void CutRelocalizer::awaitStationarySupervision(MeasurementToken& token,const std::function<bool()>& canceled) {
  if(!platform_monitor_) throw std::logic_error("Offline planner cannot acquire observations");
  bool waiting=false;
  while(rclcpp::ok()) {
    check(canceled);
    const auto state=platform_monitor_->snapshot();
    // Never let a later STABLE report erase observed movement from this session.
    if(state.token.motion!=token.motion || StationaryPlatformHistory::reportedMotion(state.message))
      StationaryPlatformHistory::check(token,state,"stationary_wait");
    if(state.stable) {
      token.continuity=state.token.continuity;
      if(waiting) RCLCPP_INFO(node_->get_logger(),"[RELOCALIZE PLATFORM RESUMED] %s; acquiring a new frame batch",state.detail().c_str());
      return;
    }
    if(!waiting) publishStatus("WAITING_FOR_PLATFORM accepted=0 "+state.detail());
    waiting=true;
    RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),5000,
        "[RELOCALIZE PLATFORM WAIT] %s; robot stationary, cancellation remains available",state.detail().c_str());
    platform_monitor_->waitForUpdate();
  }
  check(canceled);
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
    if(name=="model_side_cloud") {point.r=255;point.g=220;point.b=20;}
    if(name=="matched_side_cloud") {point.r=20;point.g=230;point.b=255;}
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
  state.update();return motion::stationaryState(state);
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
  if(planner=="PTP"&&jointMax(from,to,from.getJointModelGroup(group_name_))<.001) {
    auto output=motion::exactShortJointConnector(from,to,group_name_,group_.getEndEffectorLink(),velocity,acceleration);
    std::string why;
    if(!motion::checkedJointPath(output.trajectory_,scene,group_name_,why,.0001))
      throw std::runtime_error("short_connector_"+why);
    RCLCPP_INFO(node_->get_logger(),"[CUT SHORT CONNECTOR] delta_rad=%.9f endpoints=exact timing=joint_limits collision_step_rad=0.0001",
        jointMax(from,to,from.getJointModelGroup(group_name_)));
    return output;
  }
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
  moveit::core::robotStateToRobotStateMsg(planner=="PTP"?motion::stationaryState(from):from,request.start_state);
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
    State held=motion::stationaryState(a);
    const bool dirty=held.dirtyCollisionBodyTransforms();
    std::string failure;
    const auto transit_scene=motion::workpieceTransitScene(scene,node_->get_parameter("transit.workpiece_clearance_m").as_double());
    if(!motion::checkedStationaryState(held,transit_scene,group_name_,failure)) {
      RCLCPP_ERROR(node_->get_logger(),
          "[CUT STATION HOLD REJECT] input_transforms_dirty=%d predicate=%s",
          int(dirty),failure.c_str());
      throw std::runtime_error("Station hold rejected: "+failure);
    }
    RCLCPP_INFO(node_->get_logger(),
        "[CUT STATION HOLD] input_transforms_dirty=%d transforms_refreshed=1 collision_free=1; no motion requested",
        int(dirty));
    Plan hold;moveit::core::robotStateToRobotStateMsg(held,hold.start_state_);
    hold.trajectory_.joint_trajectory.joint_names=held.getJointModelGroup(group_name_)->getVariableNames();
    trajectory_msgs::msg::JointTrajectoryPoint point;
    held.copyJointGroupPositions(group_name_,point.positions);
    hold.trajectory_.joint_trajectory.points.push_back(point);
    return hold;
  }
  if(jointMax(a,b,a.getJointModelGroup(group_name_))<.001)
    return plan(a,b,motion::workpieceTransitScene(scene,node_->get_parameter("transit.workpiece_clearance_m").as_double()),"PTP",velocity_,acceleration_,canceled);
  auto options=cutTransitSearchParameters(*node_);
  options.velocity_scaling=velocity_;options.acceleration_scaling=acceleration_;
  options.validate=[&](const Plan& candidate) {
    const double excess=motion::maximumExcessJointTravel(candidate.trajectory_);
    if(excess<=2.0) return true;
    RCLCPP_WARN(node_->get_logger(),"[CUT STATION TRANSIT REJECT] predicate=excess_joint_travel excess_rad=%.3f limit_rad=%.3f",
        excess,2.0);
    return false;
  };
  options.guide_link=group_.getEndEffectorLink();options.scene=scene;
  options.guided_check_step_rad=0.01; // Same collision resolution as recovery admission.
  const auto* jmg=a.getJointModelGroup(group_name_);
  auto home=a;home.setToDefaultValues(jmg,inspection_home_state_);
  home.copyJointGroupPositions(jmg,options.home_joints);
  options.guided_joint_limits_rad.assign(jmg->getVariableCount(),1.25);
  options.request_plan_in_scene=[&](auto& group,auto& output,const auto& transit_scene) {
    check(canceled);
    const auto result=transit_planner_->plan(group,output,transit_scene);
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
bool CutRelocalizer::transitPathValid(const Plan& p,const planning_scene::PlanningSceneConstPtr& baseline,
    const CutLocalContext& c,bool conservative) const {
  const double margin=node_->get_parameter("transit.workpiece_clearance_m").as_double();
  std::string why;
  const bool local=motion::checkedJointPath(p.trajectory_,
      motion::workpieceTransitScene(localCutScene(baseline,c),margin),group_name_,why);
  const bool valid=local && (!conservative || motion::checkedJointPath(p.trajectory_,
      motion::workpieceTransitScene(localCutScene(baseline,CutLocalContext{}),margin),group_name_,why));
  if(!valid) RCLCPP_WARN(node_->get_logger(),"[TRANSIT REVALIDATION REJECT] predicate=%s",why.c_str());
  return valid;
}

CutRelocalizer::StationPlan CutRelocalizer::planStation(const motion::ExecutableCut& cut,
    const hb_perception::ProfileModel& geometry,const hb_robot_interfaces::msg::ProfileEstimate& estimate,
    const hb_robot::recovery::State& baseline,const std::string& cut_id,const std::string& plan_id,
    const planning_scene::PlanningSceneConstPtr& scene,const std::function<bool()>& canceled) {
  check(canceled);
  // Planning consumes intrinsics, not a new surface measurement. The persistent
  // receiver already validates the CameraInfo in latest(). Reuse it across
  // features/sweeps; a missed next frame cannot invalidate a solved cut.
  sensor_msgs::msg::CameraInfo info;
  Eigen::Isometry3d link_from_optical;
  if(planning_inputs_) {
    info=planning_inputs_->camera_info;link_from_optical=planning_inputs_->link_from_optical;
  } else {
  auto calibration=rgbd_->latest();
  const bool retained=calibration && calibration->rgb_camera_info;
  const rclcpp::Time any_valid_stamp(0,0,node_->get_clock()->get_clock_type());
  while(!calibration || !calibration->rgb_camera_info) {
    check(canceled);
    const auto rx=rgbd_->diagnostics();
    RCLCPP_INFO_THROTTLE(node_->get_logger(),*node_->get_clock(),5000,
        "[CUT STATION WAIT] feature=%s waiting_for=first_valid_camera_calibration policy=retry_until_received_or_canceled received=%zu resolved=%zu invalid=%zu matched_publishers=%zu",
        cut.name.c_str(),rx.received,rx.resolved,rx.invalid,rx.matched_publishers);
    calibration=rgbd_->acquireAfter(any_valid_stamp,500ms);
  }
  check(canceled);
  info=*calibration->rgb_camera_info;
  const auto optical=info.header.frame_id;
  // This is the fixed camera-link/optical-frame extrinsic, NOT world-to-camera.
  // Do not require historical TF at an arbitrarily old calibration timestamp.
  link_from_optical=tf2::transformToEigen(tf_->lookupTransform(camera_,optical,
      any_valid_stamp,rclcpp::Duration::from_seconds(1.0)));
  RCLCPP_INFO(node_->get_logger(),
      "[CUT STATION CALIBRATION] feature=%s source=%s frame=%s size=%ux%u fx=%.3f fy=%.3f observation_age_ms=%.1f freshness_required=0 purpose=planning_intrinsics",
      cut.name.c_str(),retained?"retained_valid_observation":"first_valid_observation",optical.c_str(),
      info.width,info.height,info.k[0],info.k[4],(node_->now()-calibration->stamp).seconds()*1000.0);
  }
  const auto optical=info.header.frame_id;
  const auto entry=first(cut.process.approach), exit=last(cut.process.retract), home=first(cut.transit_in);
  const auto* jmg=home.getJointModelGroup(group_name_);
  std::vector<double> entry_q,exit_q;
  entry.copyJointGroupPositions(jmg,entry_q);exit.copyJointGroupPositions(jmg,exit_q);
  const auto& names=jmg->getDefaultStateNames();
  if(std::find(names.begin(),names.end(),inspection_home_state_)==names.end())
    throw std::runtime_error("Home state missing from the SRDF: " + inspection_home_state_);
  auto expected_home=home;expected_home.setToDefaultValues(jmg,inspection_home_state_);expected_home.update();
  if(jointMax(home,expected_home,jmg)>1e-5)
    throw std::runtime_error("Shared station planning requires the independent home baseline: " + inspection_home_state_);
  auto feature=geometry;
  feature.cut_features.erase(std::remove_if(feature.cut_features.begin(),feature.cut_features.end(),
      [&](const auto& f){return f.name!=cut.name;}),feature.cut_features.end());
  Eigen::Isometry3d world_from_cut;tf2::fromMsg(estimate.pose,world_from_cut);
  const auto stations=motion::inspectionStations(feature,world_from_cut,0.025,standoff_,
      (entry.getGlobalLinkTransform(camera_)*link_from_optical).linear(),true);
  if(stations.size()!=1) throw std::runtime_error("Expected exactly one feature inspection station");
  const Eigen::Vector3d target=stations.front().target;
  const auto& material=feature.cut_features.front();
  const Eigen::Vector3d outward=world_from_cut.linear()*
      Eigen::Vector3d(material.outward_normal.x(),material.outward_normal.y(),0).normalized();
  const auto position_tolerance=parameter<double>(node_,"relocalization.station_position_tolerance_m",0.12);
  const auto view_tilt=parameter<double>(node_,"relocalization.station_view_tilt_rad",0.2617993877991494);
  const auto sample_count=parameter<int>(node_,"relocalization.station_samples",48);
  const auto ik_timeout=parameter<double>(node_,"relocalization.station_ik_timeout_s",0.05);
  if(!std::isfinite(position_tolerance) || position_tolerance<0 || position_tolerance>0.15 ||
      !std::isfinite(view_tilt) || view_tilt<0 || view_tilt>0.52 || sample_count<1 || sample_count>64 ||
      !std::isfinite(ik_timeout) || ik_timeout<0.001 || ik_timeout>0.2)
    throw std::runtime_error("Invalid bounded station sampling settings");
  motion::ExplorationRequest request;
  request.pos_tol=position_tolerance;request.roll_tol=3.141592653589793;
  request.optical_station_sampling=true;
  request.num_candidates=sample_count;request.ik_timeout=ik_timeout;
  request.joint_delta=station_radius_;request.link_from_view=link_from_optical;
  request.roll_axis=Eigen::Vector3d::UnitZ();
  motion::ExplorationPlanner explorer(group_.getRobotModel(),group_name_,camera_);
  InspectionViewPolicy view_policy;view_policy.max_angle_rad=view_tilt;
  const hb_perception::RawCameraProjection projection(info);
  const Eigen::Vector3d feature_start=world_from_cut*Eigen::Vector3d(material.start.x(),material.start.y(),0);
  const Eigen::Vector3d feature_end=world_from_cut*Eigen::Vector3d(material.end.x(),material.end.y(),0);
  const auto viewCheck=[&](const Eigen::Isometry3d& pose) {
    return checkInspectionView(pose,feature_start,feature_end,outward,world_from_cut.linear().col(2),
        info.width,info.height,view_policy,[&](const auto& p){return projection.project(p);});
  };
  const auto visible=[&](const Eigen::Isometry3d& pose){return bool(viewCheck(pose));};
  RCLCPP_INFO(node_->get_logger(),
      "[CUT STATION POLICY] feature=%s optical_axis=+Z max_axis_and_incidence_deg=%.1f roll=free position_radius_m=%.3f framing=full_feature end_margin_m=%.3f half_band_m=%.3f pixel_margin=%.1f",
      cut.name.c_str(),view_tilt*180/M_PI,position_tolerance,view_policy.end_margin_m,
      view_policy.half_band_m,view_policy.image_margin_px);
  size_t attempts=0,ik_failed=0,collision_rejected=0,view_rejected=0,near_rejected=0;
  size_t route_rejected=0,checked=0,duplicates=0;
  std::string last_failure="no_visible_collision_free_IK_inside_joint_bounds";
  std::vector<State> tried;
  const auto tryStation=[&](const State& sample,const std::string& origin,const LaserSweepPlan* laser=nullptr) -> std::optional<StationPlan> {
    const auto state=motion::stationaryState(sample);
    check(canceled);
    if(std::any_of(tried.begin(),tried.end(),[&](const auto& old){return jointMax(old,state,jmg)<1e-4;})) {
      ++duplicates;return {};
    }
    tried.push_back(state);++checked;
    const auto optical_pose=state.getGlobalLinkTransform(camera_)*link_from_optical;
    const Eigen::Vector3d p=optical_pose.inverse()*target;
    const double entry_dq=jointMax(state,entry,jmg),exit_dq=jointMax(state,exit,jmg);
    std::vector<double> candidate_q;state.copyJointGroupPositions(jmg,candidate_q);
    const double branch_dq=cutStationBranchDistance(candidate_q,entry_q,exit_q);
    const auto framing=viewCheck(optical_pose);
    std::string failed;
    if(!state.satisfiesBounds(jmg)) {failed="joint_limits";++near_rejected;}
    else if(branch_dq>station_radius_) {failed="cut_joint_envelope";++near_rejected;}
    else if(scene->isStateColliding(state,group_name_)) {failed="collision";++collision_rejected;}
    else if(!(failed=framing.failed).empty()) ++view_rejected;
    RCLCPP_INFO(node_->get_logger(),
        "[CUT STATION CANDIDATE] feature=%s origin=%s candidate=%zu entry_dq=%.3f exit_dq=%.3f branch_dq=%.3f radius=%.3f target_in_camera=[%.3f %.3f %.3f] axis_deg=%.1f incidence_deg=%.1f framed=%zu/%zu pixel_margin=%.1f result=%s",
        cut.name.c_str(),origin.c_str(),checked,entry_dq,exit_dq,branch_dq,station_radius_,p.x(),p.y(),p.z(),framing.axis_angle_rad*180/M_PI,framing.incidence_rad*180/M_PI,
        framing.visible,framing.required,framing.pixel_margin,failed.empty()?"checking_connectors":failed.c_str());
    if(station_observer_) station_observer_(state,origin,failed.empty()?"checking_connectors":failed);
    if(!failed.empty()) {last_failure="origin="+origin+" predicate="+failed;return {};}
    std::string stage="station_to_entry";
    try {
      StationPlan result;
      result.feature=material;result.camera_info=info;
      result.station_to_entry=transit(state,entry,scene,canceled);
      stage="exit_to_station";
      result.exit_to_station=transit(exit,state,scene,canceled);
      // These are the same static-scene connectors in reverse, not two more
      // stochastic planning problems. Preserve timings and stopped endpoints.
      const auto reversed=[&](const Plan& forward) {
        Plan reverse;moveit::core::robotStateToRobotStateMsg(last(forward),reverse.start_state_);
        reverse.trajectory_=motion::reverseStoppedTrajectory(forward.trajectory_);
        if(!scene->isPathValid(reverse.start_state_,reverse.trajectory_,group_name_))
          throw std::runtime_error("Reversed station connector is invalid");
        return reverse;
      };
      stage="reverse_checked_connectors";
      const auto entry_to_station=reversed(result.station_to_entry);
      const auto station_to_exit=reversed(result.exit_to_station);
      stage="reuse_nominal_home_routes";
      if(!cut.transit_out) throw std::runtime_error("Nominal return-home path missing");
      result.to_station=joinStationPlans(cut.transit_in,entry_to_station);
      const auto to_home=joinStationPlans(station_to_exit,*cut.transit_out);
      std::string home_endpoints;
      if(!motion::checkStoredRouteEndpoints(to_home.trajectory_,state,expected_home,group_name_,home_endpoints))
        throw std::runtime_error("Stored station home route: "+home_endpoints);
      std::string route_failure;
      if(!motion::checkedJointPath(result.to_station.trajectory_,scene,group_name_,route_failure,.01) ||
          !motion::checkedJointPath(to_home.trajectory_,scene,group_name_,route_failure,.01))
        throw std::runtime_error("Reused home route is invalid in station scene: "+route_failure);
      auto& c=result.context;
      c.header.frame_id=frame_;c.header.stamp=node_->now();c.source_plan_id=plan_id;
      c.context_id=plan_id+"/station";c.cut_id=cut_id;c.feature_id=cut.name;c.baseline=baseline;
      c.estimate=estimate;c.camera_link=camera_;c.optical_frame=optical;c.correction.rotation.w=1;
      c.station.name=jmg->getVariableNames();state.copyJointGroupPositions(jmg,c.station.position);
      c.optical_pose=tf2::toMsg(optical_pose);
      c.home_start=to_home.start_state_;c.home_trajectory=to_home.trajectory_;
      RCLCPP_INFO(node_->get_logger(),"[CUT HOME ROUTE CHECK] feature=%s context=%s home=%s %s",
          cut.name.c_str(),c.context_id.c_str(),inspection_home_state_.c_str(),home_endpoints.c_str());
      stage="camera_and_laser_round_trip";
      if(laser) publishLaserStation(*laser,c,state,scene);
      else prepareLaserStation(c,material,state,entry,exit,scene,canceled);
      {
        std::lock_guard<std::mutex> lock(attitude_mutex_);
        if(attitude_reference_id_==baseline.scene_id) result.baseline_attitude=reference_attitude_;
      }
      RCLCPP_INFO(node_->get_logger(),
          "[CUT STATION] feature=%s context=%s origin=%s entry_dq=%.3f exit_dq=%.3f checked=%zu IK=%zu ik_failed=%zu route_rejected=%zu attitude_baseline=%d",
          cut.name.c_str(),c.context_id.c_str(),origin.c_str(),entry_dq,exit_dq,checked,attempts,ik_failed,
          route_rejected,bool(result.baseline_attitude));
      if(station_observer_) station_observer_(state,origin,"accepted");
      return result;
    } catch(const std::exception& error) {
      check(canceled);++route_rejected;last_failure="origin="+origin+" stage="+stage+" "+error.what();
      if(station_observer_) station_observer_(state,origin,last_failure);
      RCLCPP_WARN(node_->get_logger(),"[CUT STATION ROUTE] feature=%s rejected: %s",cut.name.c_str(),last_failure.c_str());
      return {};
    }
  };
  // First try the existing cut branch directly, including its midpoint. No IK
  // is needed if the camera already has a usable feature view at those joints.
  const auto direct=cutStationJointSamples(entry_q,exit_q);
  auto middle=entry;middle.setJointGroupPositions(jmg,direct.front().positions);middle.update();
  const auto station_order=parameter<std::string>(node_,"relocalization.station_planning_order","laser_first");
  if(station_order!="laser_first"&&station_order!="camera_first") throw std::invalid_argument("station_planning_order must be laser_first or camera_first");
  if(laser_required_&&station_order=="laser_first") {
    std::optional<StationPlan> selected;
    LaserStationSearch search;
    std::size_t camera_search_index=0;
    search.candidates=[&](const robot_trajectory::RobotTrajectory& sweep) {
      // Timed scan states are geometric seeds, not moving boundary conditions.
      // Keep the original sweep untouched for execution and route validation.
      const auto laser_middle=motion::stationaryState(sweep.getWayPoint(sweep.getWayPointCount()/2));
      const auto laser_start=motion::stationaryState(sweep.getFirstWayPoint());
      const auto laser_end=motion::stationaryState(sweep.getLastWayPoint());
      ++camera_search_index;
      const bool detail=camera_search_index<=3 || camera_search_index%10==0;
      std::vector<State> cameras;
      std::map<std::string,std::size_t> rejects,view_failures;
      const auto add_camera=[&](const State& q,const char* source) {
        std::vector<double> positions;q.copyJointGroupPositions(jmg,positions);
        const double branch=cutStationBranchDistance(positions,entry_q,exit_q);
        const auto pose=q.getGlobalLinkTransform(camera_)*link_from_optical;
        const auto view=viewCheck(pose);
        const bool bounds=q.satisfiesBounds(jmg),near=branch<=station_radius_;
        // Preserve the original cheap-predicate order: diagnostics must not
        // introduce collision work for a pose already rejected by bounds/view.
        const bool collision_checked=bounds && near && bool(view);
        const bool colliding=collision_checked && scene->isStateColliding(q,group_name_);
        if(!bounds) ++rejects["joint_bounds"];
        if(!near) ++rejects["cut_joint_envelope"];
        if(!view) ++rejects[view.failed];
        if(colliding) ++rejects["collision"];
        if(detail && std::string(source)!="camera_ik") {
          const Eigen::Vector3d p=pose.inverse()*target;
          std::string pair=collision_checked?"clear":"not_checked_prerequisite_failed";
          if(colliding) {
            collision_detection::CollisionRequest req;collision_detection::CollisionResult res;
            req.group_name=group_name_;req.contacts=true;req.max_contacts=1;scene->checkCollision(req,res,q);
            if(!res.contacts.empty()) pair=res.contacts.begin()->first.first+"/"+res.contacts.begin()->first.second;
          }
          RCLCPP_INFO(node_->get_logger(),
              "[CUT CAMERA AT LASER] feature=%s search=%zu source=%s view=%s target_camera_m=[%.3f %.3f %.3f] axis_deg=%.2f incidence_deg=%.2f angle_limit_deg=%.2f framed=%zu/%zu pixel_margin=%.1f required_margin=%.1f bounds=%d cut_branch_rad=%.3f cut_branch_limit_rad=%.3f collision=%s distance_to_camera_target_mm=%.1f",
              cut.name.c_str(),camera_search_index,source,view.failed.empty()?"PASS":view.failed.c_str(),
              p.x(),p.y(),p.z(),view.axis_angle_rad*180/M_PI,view.incidence_rad*180/M_PI,view_tilt*180/M_PI,
              view.visible,view.required,view.pixel_margin,view_policy.image_margin_px,int(bounds),branch,station_radius_,pair.c_str(),
              1000*(pose.translation()-(target+standoff_*outward)).norm());
        }
        if(!bounds || !near || !view || colliding) return;
        if(std::none_of(cameras.begin(),cameras.end(),[&](const auto& old){return jointMax(old,q,jmg)<1e-4;})) cameras.push_back(motion::stationaryState(q));
        else ++rejects["duplicate"];
      };
      add_camera(laser_middle,"laser_middle");add_camera(laser_start,"laser_start");add_camera(laser_end,"laser_end");
      const auto direct_cameras=cameras.size();
      const Eigen::Isometry3d optical_pose=laser_middle.getGlobalLinkTransform(camera_)*link_from_optical;
      const auto wanted=frontInspectionPose(target+standoff_*outward,outward,optical_pose.linear());
      auto camera_request=request;camera_request.num_candidates=std::min(sample_count,12);
      camera_request.joint_delta=laser_config_->station_delta;
      const auto diagnostic_visible=[&](const Eigen::Isometry3d& pose) {
        const auto view=viewCheck(pose);
        if(!view) ++view_failures[view.failed];
        return bool(view);
      };
      const auto views=explorer.sampleViews({laser_middle,laser_start,laser_end},wanted,
          camera_request,scene,3*(camera_request.num_candidates+1),diagnostic_visible,canceled);
      for(const auto& view:views.views) add_camera(view.robot_state,"camera_ik");
      std::stable_sort(cameras.begin(),cameras.end(),[&](const auto& a,const auto& b) {
        return jointMax(a,laser_middle,jmg)<jointMax(b,laser_middle,jmg);
      });
      const auto counts=[](const auto& values) {std::ostringstream out;for(const auto& x:values) out<<x.first<<'='<<x.second<<' ';return out.str();};
      RCLCPP_INFO(node_->get_logger(),
          "[CUT STATION LASER FIRST] feature=%s search=%zu sweep_points=%zu nearby_cameras=%zu direct_laser_camera=%zu sampled_targets=%zu configured_samples=%d coupled_sample_cap=%zu camera_IK=%zu ik_no_solution=%zu ik_bounds=%zu target_view_rejected=%zu solved_view_rejected=%zu infeasible=%zu collision=%zu first_collision_pair=%s duplicate=%zu solved_views=%zu post_filter={%s} view_predicates={%s} seed_consistency_rad=%.3f cut_branch_limit_rad=%.3f ik_timeout_ms=%.1f camera_roll=free; IK_no_solution_is_not_proof_of_unreachability",
          cut.name.c_str(),camera_search_index,sweep.getWayPointCount(),cameras.size(),direct_cameras,views.candidates,
          sample_count,camera_request.num_candidates,views.ik_attempts,views.ik_no_solution,views.joint_bounds_rejected,
          views.target_view_rejected,views.solved_view_rejected,views.feasibility_rejected,views.collision_rejected-views.feasibility_rejected,
          views.first_collision_pair.empty()?"none":views.first_collision_pair.c_str(),views.duplicates,views.views.size(),
          counts(rejects).c_str(),counts(view_failures).c_str(),camera_request.joint_delta,station_radius_,1000*ik_timeout);
      return cameras;
    };
    search.accept=[&](const LaserSweepPlan& route,const State& camera) {
      selected=tryStation(camera,"laser_first",&route);return bool(selected);
    };
    searchLaserFirst(material,estimate,middle,entry,exit,scene,search,canceled);
    if(selected) return *selected;
    throw std::runtime_error("Laser-first search returned no complete camera/cut station graph");
  }
  for(const auto& candidate:direct) {
    auto state=entry;state.setJointGroupPositions(jmg,candidate.positions);state.update();
    if(auto result=tryStation(state,"cut_"+candidate.name)) return *result;
  }
  const Eigen::Isometry3d middle_optical=middle.getGlobalLinkTransform(camera_)*link_from_optical;
  std::vector<std::pair<std::string,Eigen::Isometry3d>> nominal;
  const auto add=[&](const std::string& name,const Eigen::Isometry3d& pose) {
    if(std::none_of(nominal.begin(),nominal.end(),[&](const auto& old){return old.second.matrix().isApprox(pose.matrix(),1e-6);}))
      nominal.emplace_back(name,pose);
  };
  if(laser_required_) {
    const auto* sensor=group_.getRobotModel()->getLinkModel(laser_config_->sensor_frame);
    const Eigen::Isometry3d body_from_sensor=middle.getGlobalLinkTransform(camera_).inverse()*middle.getGlobalLinkTransform(sensor);
    const LaserLineGeometry laser_geometry(material,world_from_cut);
    for(bool flip:{false,true}) {
      const Eigen::Isometry3d optical=laser_geometry.pose(.5,laser_config_->standoff,flip)*body_from_sensor.inverse()*link_from_optical;
      add(flip?"laser_roll_180":"laser_roll_0",
          frontInspectionPose(target+standoff_*outward,outward,optical.linear()));
    }
  }
  if((middle_optical.translation()-target).norm()>0.05)
    add("front_from_midpoint",frontInspectionPose(middle_optical.translation(),outward,middle_optical.linear()));
  for(const auto& seed:std::vector<std::pair<const char*,const State*>>{{"aim_from_approach",&entry},{"aim_from_retract",&exit}}) {
    const Eigen::Isometry3d pose=seed.second->getGlobalLinkTransform(camera_)*link_from_optical;
    if((pose.translation()-target).norm()>0.05)
      add(seed.first,frontInspectionPose(pose.translation(),outward,pose.linear()));
  }
  for(const auto& seed:std::vector<std::pair<const char*,const State*>>{
      {"normal_approach",&entry},{"normal_retract",&exit},{"normal_home_roll",&home}}) {
    const auto oriented=motion::inspectionStations(feature,world_from_cut,0.025,standoff_,
        (seed.second->getGlobalLinkTransform(camera_)*link_from_optical).linear(),true);
    add(seed.first,oriented.front().camera_poses.front());
  }
  const Eigen::Vector2d tangent2=(material.end-material.start).cast<double>().normalized();
  const Eigen::Vector3d tangent=world_from_cut.linear()*Eigen::Vector3d(tangent2.x(),tangent2.y(),0);
  // Small bounded direction alternatives only. All direct and IK candidates
  // pass the same front-facing/full-feature check; there is no oblique bypass.
  for(const auto& axis:std::vector<std::pair<const char*,Eigen::Vector3d>>{
      {"tangent",tangent},{"axial",world_from_cut.linear().col(2)}})
    for(const double sign:{-1.0,1.0}) {
      const Eigen::Vector3d position=target+standoff_*(Eigen::AngleAxisd(sign*view_tilt*.5,axis.second)*outward);
      add(std::string("bounded_front_")+axis.first+(sign<0?"_minus":"_plus"),
          cutStationLookAt(position,target,middle_optical.linear()));
    }
  const std::vector<State> seeds{middle,entry,exit};
  for(const auto& branch:nominal) {
    check(canceled);
    const auto began=std::chrono::steady_clock::now();
    // Retain the finite sample set before applying the cut-branch envelope.
    auto branch_request=request;
    // Two undirected-line alternatives already cover the laser roll. Keep
    // these first candidates near it; retain free-roll camera fallback below.
    if(branch.first.rfind("laser_roll_",0)==0) branch_request.roll_tol=.15;
    const auto sampled=explorer.sampleViews(seeds,branch.second,branch_request,scene,
        seeds.size()*(branch_request.num_candidates+1),visible,canceled);
    if(sampled.stopped) check(canceled);
    attempts+=sampled.ik_attempts;ik_failed+=sampled.ik_failed;
    collision_rejected+=sampled.collision_rejected;view_rejected+=sampled.view_rejected;
    const Eigen::Quaterniond q(branch.second.linear());
    RCLCPP_INFO(node_->get_logger(),
        "[CUT STATION IK] feature=%s branch=%s candidates=%zu seeds=%zu IK=%zu failed=%zu collision=%zu visibility=%zu solutions=%zu duplicates=%zu pos_tol=%.3f roll_tol=%.3f joint_radius=%.3f ik_timeout_s=%.3f elapsed_ms=%.1f camera_xyz=[%.3f %.3f %.3f] q_xyzw=[%.4f %.4f %.4f %.4f]",
        cut.name.c_str(),branch.first.c_str(),sampled.candidates,seeds.size(),sampled.ik_attempts,sampled.ik_failed,
        sampled.collision_rejected,sampled.view_rejected,sampled.views.size(),sampled.duplicates,
        branch_request.pos_tol,branch_request.roll_tol,station_radius_,branch_request.ik_timeout,
        std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count(),
        branch.second.translation().x(),branch.second.translation().y(),branch.second.translation().z(),q.x(),q.y(),q.z(),q.w());
    auto views=sampled.views;
    std::sort(views.begin(),views.end(),[&](const auto& a,const auto& b) {
      return jointMax(a.robot_state,entry,jmg)+jointMax(a.robot_state,exit,jmg)<
             jointMax(b.robot_state,entry,jmg)+jointMax(b.robot_state,exit,jmg);
    });
    for(const auto& view:views) if(auto result=tryStation(view.robot_state,branch.first)) return *result;
  }
  // Distinguish a tight seed-consistency failure from a generally unreachable
  // nominal view. This finite probe widens only the solver search; acceptance
  // still enforces the configured distance outside the established cut branch.
  auto probe=request;probe.num_candidates=0;probe.joint_delta=3.141592653589793;
  probe.ik_timeout=std::max(0.1,request.ik_timeout);
  const auto probed=explorer.sampleViews(seeds,stations.front().camera_poses.front(),probe,scene,
      seeds.size(),visible,canceled);
  attempts+=probed.ik_attempts;ik_failed+=probed.ik_failed;
  collision_rejected+=probed.collision_rejected;view_rejected+=probed.view_rejected;
  RCLCPP_INFO(node_->get_logger(),
      "[CUT STATION IK PROBE] feature=%s IK=%zu failed=%zu collision=%zu visibility=%zu solutions=%zu solver_seed_radius=%.3f acceptance_radius=%.3f",
      cut.name.c_str(),probed.ik_attempts,probed.ik_failed,probed.collision_rejected,probed.view_rejected,
      probed.views.size(),probe.joint_delta,station_radius_);
  for(const auto& view:probed.views) if(auto result=tryStation(view.robot_state,"solver_consistency_probe")) return *result;
  RCLCPP_ERROR(node_->get_logger(),
      "[CUT STATION EXHAUSTED] feature=%s direct=%zu branches=%zu checked=%zu IK=%zu ik_failed=%zu collision=%zu visibility=%zu joint_bound=%zu route_rejected=%zu duplicates=%zu last=%s",
      cut.name.c_str(),direct.size(),nominal.size(),checked,attempts,ik_failed,collision_rejected,view_rejected,
      near_rejected,route_rejected,duplicates,last_failure.c_str());
  throw std::runtime_error("No nearby inspection station: feature="+cut.name+" IK="+std::to_string(attempts)+
      " ik_failed="+std::to_string(ik_failed)+" collision="+std::to_string(collision_rejected)+
      " visibility="+std::to_string(view_rejected)+" joint_bound="+std::to_string(near_rejected)+
      " route_rejected="+std::to_string(route_rejected)+" last="+last_failure);
}

CutLocalContext CutRelocalizer::measure(const StationPlan& station,
    const hb_robot_interfaces::msg::WorkpieceReference& reference,const hb_perception::ProfileModel& geometry,
    const MeasurementToken& token,const std::function<bool()>& canceled) {
  if(planning_inputs_) throw std::logic_error("Offline planner cannot acquire observations");
  auto context=station.context;
  const auto empty=std::make_shared<hb_perception::PointCloud>();
  for(const auto& entry:cloud_pubs_) publishCloud(entry.first,empty,node_->now());
  publishStatus("BEGIN feature="+context.feature_id+" plan="+context.source_plan_id+" accepted=0 mode="+
      local_registration::correctionModeName(correction_mode_));
  const auto check_measurement=[&](const char* stage) {
    check(canceled);
    checkStationarySupervision(token,stage);
  };
  check_measurement("reference_processing");
  if(reference.cloud.header.frame_id!=frame_ || reference.estimate.header.frame_id!=frame_ ||
      workpiece::referenceId(reference)!=context.baseline.scene_id)
    throw std::runtime_error("Local reference identity/frame mismatch");
  Eigen::Isometry3d correction=Eigen::Isometry3d::Identity();
  context.attitude_prior_used=false;
  const bool allow_rotation=local_registration::allowsRotation(correction_mode_);
  const auto current_attitude=attitude();
  if(allow_rotation && use_attitude_ && station.baseline_attitude && current_attitude) {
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
  } else if(allow_rotation && require_attitude_) throw std::runtime_error("Fresh reference/station attitude prior unavailable");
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
  local_registration::ModelPatch model_patch;
  const bool model_strategy=registration_strategy_=="model_surfaces";
  if(model_strategy) {
    std::vector<local_registration::ModelLine> boundary;
    for(const auto& primitive:geometry.boundary) {
      if(const auto* line=std::get_if<hb_perception::LineSegment2D>(&primitive))
        boundary.push_back({line->a.cast<double>(),line->b.cast<double>()});
      else {
        const auto& arc=std::get<hb_perception::ArcSegment2D>(primitive);
        const int steps=std::max(1,int(std::ceil(std::abs(arc.end-arc.start)*arc.radius/model_spacing_)));
        for(int i=0;i<steps;++i) {
          const double u=arc.start+(arc.end-arc.start)*i/steps,v=arc.start+(arc.end-arc.start)*(i+1)/steps;
          boundary.push_back({arc.center.cast<double>()+arc.radius*Eigen::Vector2d(std::cos(u),std::sin(u)),
                             arc.center.cast<double>()+arc.radius*Eigen::Vector2d(std::cos(v),std::sin(v))});
        }
      }
    }
    Eigen::Isometry3d optical;tf2::fromMsg(context.optical_pose,optical);
    model_patch=local_registration::sampleModelPatch(boundary,a,b,
        prior_local_from_world*optical.translation(),axial_half_band_,model_spacing_,adjoining_extent_);
    for(auto& face:model_patch.faces) face.normal=nominal.linear()*face.normal;
    for(auto& sample:model_patch.samples) {
      sample.point=nominal*sample.point;
      hb_perception::PointT p;p.getVector3fMap()=sample.point.cast<float>();p.r=40;p.g=160;p.b=255;source->push_back(p);
    }
  } else {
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
  }
  const size_t reference_patch_points=source->size();
  if(!model_strategy) source=voxel(source);
  publishCloud("reference_cloud",source,node_->now());
  publishCloud("prior_cloud",transformed(source,correction),node_->now());
  auto target=std::make_shared<hb_perception::PointCloud>();
  hb_perception::PointCloud::Ptr last_raw;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr last_info;
  Eigen::Isometry3d last_camera=Eigen::Isometry3d::Identity();
  auto boundary=node_->now();
  const auto began=std::chrono::steady_clock::now();
  const auto deadline=began+std::chrono::duration<double>(capture_timeout_);
  const auto before_rx=rgbd_->diagnostics();
  int frames=0,acquire_timeouts=0;size_t raw_points=0;
  double acquisition_ms=0,processing_ms=0;
  RCLCPP_INFO(node_->get_logger(),
      "[CUT LOCAL ACQUIRE] feature=%s required_frames=%d completion=%s timeout_s=%.1f; fresh observations after station arrival only",
      context.feature_id.c_str(),capture_frames_,capture_timeout_>0?"frame_count_or_explicit_timeout":"frame_count",capture_timeout_);
  while(frames<capture_frames_ && (capture_timeout_==0 || std::chrono::steady_clock::now()<deadline)) {
    check_measurement("acquisition");
    const auto acquisition_start=std::chrono::steady_clock::now();
    auto observation=rgbd_->acquireAfter(boundary,500ms);
    const auto processing_start=std::chrono::steady_clock::now();
    acquisition_ms+=std::chrono::duration<double,std::milli>(processing_start-acquisition_start).count();
    if(!observation) {
      ++acquire_timeouts;
      RCLCPP_INFO_THROTTLE(node_->get_logger(),*node_->get_clock(),5000,
          "[CUT LOCAL WAIT] feature=%s frames=%d/%d acquisition_timeouts=%d; retrying camera delivery",
          context.feature_id.c_str(),frames,capture_frames_,acquire_timeouts);
      continue;
    }
    boundary=observation->stamp;
    if(!observation->rgb_camera_info || observation->rgb_camera_info->header.frame_id!=context.optical_frame ||
        observation->camera_pose.header.frame_id!=frame_) throw std::runtime_error("Local camera frame changed");
    check_measurement("depth_conversion");
    const auto raw=kerfObservationCloud(*observation,1.2);
    check_measurement("depth_conversion_complete");
    raw_points+=raw->size();
    const Eigen::Isometry3d camera=tf2::transformToEigen(observation->camera_pose);
    Eigen::Isometry3d expected;tf2::fromMsg(context.optical_pose,expected);
    if((camera.translation()-expected.translation()).norm()>0.02 ||
        Eigen::AngleAxisd(camera.linear().transpose()*expected.linear()).angle()>0.05)
      throw std::runtime_error("Robot left the stored inspection station");
    const Eigen::Isometry3d local_from_camera=prior_local_from_world*camera;
    size_t checked_points=0;
    for(auto p:*raw) {
      if((checked_points++ % 4096)==0) check_measurement("cloud_crop");
      if(!pcl::isFinite(p)) continue;
      const Eigen::Vector3d point=p.getVector3fMap().cast<double>();
      const Eigen::Vector3d local_point=local_from_camera*point;
      if(model_strategy ? !local_registration::modelObservationRegion(local_point,a,b,axial_half_band_,observed_margin_)
                        : !patch.contains(local_point,observed_margin_)) continue;
      p.getVector3fMap()=(camera*point).cast<float>();target->push_back(p);
    }
    if(target->size()>2000000) throw std::runtime_error("Local point budget exceeded");
    ++frames;
    last_raw=raw;last_camera=camera;last_info=observation->rgb_camera_info;
    processing_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-processing_start).count();
    RCLCPP_INFO(node_->get_logger(),"[CUT LOCAL SAMPLE] feature=%s frames=%d/%d relevant_returns=%zu",
        context.feature_id.c_str(),frames,capture_frames_,target->size());
  }
  check_measurement("cloud_downsample");
  const size_t observed_patch_points=target->size();
  target=voxel(target);
  // Publish the camera observation independently of the fitting crop. An empty
  // fit cloud must not hide a real surface lying just outside that crop.
  if(last_raw) publishCloud("observed_cloud",transformed(voxel(last_raw),last_camera),boundary);
  publishCloud("fit_cloud",target,boundary);
  if(model_strategy && last_info) {
    // Image bounds are a visibility mask only, never a geometric edge target.
    auto& samples=model_patch.samples;
    const Eigen::Isometry3d camera_from_world=last_camera.inverse()*correction;
    samples.erase(std::remove_if(samples.begin(),samples.end(),[&](const auto& sample) {
      const Eigen::Vector3d p=camera_from_world*sample.point;
      if(p.z()<=.05) return true;
      const double u=last_info->k[0]*p.x()/p.z()+last_info->k[2];
      const double v=last_info->k[4]*p.y()/p.z()+last_info->k[5];
      return u<4 || v<4 || u+4>=last_info->width || v+4>=last_info->height;
    }),samples.end());
    source->clear();auto sides=std::make_shared<hb_perception::PointCloud>();
    for(const auto& sample:samples) {
      hb_perception::PointT p;p.getVector3fMap()=sample.point.cast<float>();p.r=40;p.g=160;p.b=255;source->push_back(p);
      if(!model_patch.faces[sample.face].selected) sides->push_back(p);
    }
    publishCloud("reference_cloud",source,boundary);
    publishCloud("prior_cloud",transformed(source,correction),boundary);
    publishCloud("model_side_cloud",transformed(sides,correction),boundary);
  }
  auto depth_source=source;
  if(model_strategy && correction_mode_==local_registration::CorrectionMode::DepthOnly) {
    depth_source=std::make_shared<hb_perception::PointCloud>();
    for(size_t i=0;i<model_patch.samples.size();++i)
      if(model_patch.faces[model_patch.samples[i].face].selected) depth_source->push_back(source->at(i));
  }
  const LocalCaptureCoverage coverage{frames,capture_frames_,min_capture_frames_,source->size(),target->size(),size_t(min_points_)};
  const auto rx=rgbd_->diagnostics();
  std::ostringstream capture_detail;
  capture_detail << "feature=" << context.feature_id << " plan=" << context.source_plan_id << " " << coverage.detail()
      << " reference_patch_raw=" << reference_patch_points << " observed_patch_raw=" << observed_patch_points
      << " raw_depth_points=" << raw_points << " acquire_timeouts=" << acquire_timeouts
      << " acquisition_ms=" << acquisition_ms << " processing_ms=" << processing_ms
      << " elapsed_ms=" << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count()
      << " limit_s=" << capture_timeout_ << " axial_half_band_m=" << axial_half_band_
      << " feature_length_m=" << (b-a).norm() << " strategy=" << registration_strategy_
      << " observed_coordinate_margin=" << (model_strategy?observed_margin_/(b-a).norm():.15)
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
  double rms=0,overlap=0;unsigned rank=0;
  std::string strategy_detail;
  if(correction_mode_==local_registration::CorrectionMode::DepthOnly) {
    check_measurement("depth_offset");
    const Eigen::Vector2d normal2=selected->outward_normal.cast<double>().normalized();
    const Eigen::Vector3d normal=nominal.linear()*Eigen::Vector3d(normal2.x(),normal2.y(),0);
    std::vector<double> depths;
    auto interior=std::make_shared<hb_perception::PointCloud>();
    for(const auto& p:*target) {
      const Eigen::Vector3d local=nominal_from_world*p.getVector3fMap().cast<double>();
      const double s=patch.coordinate(local);
      // Keep the central feature surface, excluding flange/web transitions.
      if(s<0.08 || s>0.92) continue;
      depths.push_back(normal2.dot(local.head<2>()-a));interior->push_back(p);
    }
    if(depths.size()<size_t(min_points_))
      throw LocalFitRejected("Depth fit rejected: predicate=interior_points points="+std::to_string(depths.size())+
          " minimum="+std::to_string(min_points_));
    const auto fit=local_registration::fitDepthOffset(depths,max_rms_);
    // A depth-only fit has exactly one observed degree of freedom.
    correction=Eigen::Isometry3d::Identity();correction.translation()=fit.offset*normal;
    rms=fit.rms;rank=1;
    pcl::KdTreeFLANN<hb_perception::PointT> depth_tree;depth_tree.setInputCloud(interior);
    std::vector<int> index(1);std::vector<float> distance(1);
    size_t eligible=0,matched=0;
    const double support_distance=std::min(correspondence_,std::max(0.006,2*max_rms_));
    for(const auto& p:*depth_source) {
      const Eigen::Vector3d local=nominal_from_world*p.getVector3fMap().cast<double>();
      const double s=patch.coordinate(local);if(s<0.08 || s>0.92) continue;
      ++eligible;hb_perception::PointT query;
      query.getVector3fMap()=(correction*p.getVector3fMap().cast<double>()).cast<float>();
      if(depth_tree.nearestKSearch(query,1,index,distance)==1 && distance[0]<=support_distance*support_distance) ++matched;
    }
    overlap=eligible?double(matched)/eligible:0;
    std::string failed;
    const auto add=[&](const char* p){if(!failed.empty()) failed+=",";failed+=p;};
    if(fit.inliers<size_t(min_points_)) add("inlier_count");
    if(fit.inlier_fraction<0.5) add("inlier_fraction");
    if(std::abs(fit.offset)>max_translation_) add("depth_bound");
    if(rms>max_rms_) add("final_rms");
    if(matched<size_t(min_points_) || overlap<0.5) add("surface_coverage");
    std::ostringstream detail;
    detail<<"mode=depth_only rotation=locked feature="<<context.feature_id<<" offset_m="<<fit.offset
      <<" limit_m="<<max_translation_<<" interior_points="<<depths.size()<<" inliers="<<fit.inliers
      <<" inlier_fraction="<<fit.inlier_fraction<<" rms_m="<<rms<<" rms_limit_m="<<max_rms_
      <<" matched="<<matched<<" eligible="<<eligible<<" overlap="<<overlap<<" min_overlap=0.5";
    publishCloud("aligned_cloud",transformed(source,correction),boundary);
    if(!failed.empty()) {
      const auto reason="Depth fit rejected: failed="+failed+" "+detail.str();
      publishStatus("FIT_REJECTED accepted=0 "+reason);
      RCLCPP_ERROR(node_->get_logger(),"[CUT LOCAL FIT] %s",reason.c_str());
      throw LocalFitRejected(reason);
    }
    RCLCPP_INFO(node_->get_logger(),"[CUT LOCAL DEPTH] %s",detail.str().c_str());
  } else if(model_strategy) {
    check_measurement("model_normal_estimation");
    pcl::NormalEstimation<hb_perception::PointT,pcl::Normal> estimator;
    estimator.setInputCloud(target);estimator.setKSearch(15);
    pcl::PointCloud<pcl::Normal> normals;estimator.compute(normals);
    local_registration::ModelEquations equations;
    std::vector<local_registration::ModelMatch> matches;
    const auto evaluate=[&]() {
      matches.clear();
      for(size_t face=0;face<model_patch.faces.size();++face) {
        check_measurement("model_correspondences");
        const Eigen::Vector3d n=correction.linear()*model_patch.faces[face].normal;
        auto support=std::make_shared<hb_perception::PointCloud>();std::vector<size_t> ids;
        for(size_t i=0;i<target->size();++i) {
          const auto& q=normals[i];Eigen::Vector3d observed_n(q.normal_x,q.normal_y,q.normal_z);
          if(!observed_n.allFinite() || observed_n.norm()<.5 || !std::isfinite(q.curvature) || q.curvature>.1 ||
              std::abs(observed_n.normalized().dot(n))<std::cos(model_normal_angle_)) continue;
          observed_n.normalize();
          if(observed_n.dot(last_camera.translation()-target->at(i).getVector3fMap().cast<double>())<0) observed_n=-observed_n;
          if(observed_n.dot(n)<std::cos(model_normal_angle_)) continue;
          support->push_back(target->at(i));ids.push_back(i);
        }
        if(support->empty()) continue;
        pcl::KdTreeFLANN<hb_perception::PointT> tree;tree.setInputCloud(support);
        std::vector<int> index(1);std::vector<float> distance(1);
        for(const auto& sample:model_patch.samples) {
          if(sample.face!=face) continue;
          const Eigen::Vector3d x=correction*sample.point;
          hb_perception::PointT query;query.getVector3fMap()=x.cast<float>();
          if(tree.nearestKSearch(query,1,index,distance)!=1 || distance[0]>correspondence_*correspondence_) continue;
          const size_t observed_index=ids[index[0]];
          matches.push_back({x,target->at(observed_index).getVector3fMap().cast<double>(),n,face,observed_index});
        }
      }
      equations=local_registration::modelEquations(model_patch,matches,correction*nominal.translation(),model_min_unique_);
      rms=equations.selected_rms;
      overlap=equations.selected_samples?double(equations.selected_matches)/equations.selected_samples:0;
    };
    const auto reject=[&](const std::string& predicate) {
      std::ostringstream d;d << "Model fit rejected: predicate=" << predicate << " feature=" << context.feature_id
          << " selected_matches=" << equations.selected_matches << " minimum=" << min_points_
          << " selected_rms_m=" << rms << " limit_m=" << max_rms_ << " overlap=" << overlap
          << " side_faces=" << equations.side_faces << " side_matches=" << equations.side_matches
          << " side_rms_m=" << equations.side_rms << " rank=" << rank
          << " displacement_m=" << (correction*nominal.translation()-nominal.translation()).norm()
          << " displacement_limit_m=" << max_translation_ << " rotation_rad=" << Eigen::AngleAxisd(correction.linear()).angle()
          << " rotation_limit_rad=" << max_rotation_;
      publishCloud("aligned_cloud",transformed(source,correction),boundary);
      publishStatus("FIT_REJECTED accepted=0 strategy=model_surfaces "+d.str());
      RCLCPP_ERROR(node_->get_logger(),"[CUT LOCAL MODEL] %s",d.str().c_str());
      return LocalFitRejected(d.str());
    };
    for(int iteration=0;iteration<30;++iteration) {
      check_measurement("model_icp");evaluate();
      if(equations.selected_matches<size_t(min_points_)) throw reject("selected_surface_support");
      const auto step=local_registration::icpStep(equations.h,equations.gradient,correction_mode_);rank=step.rank;
      if(rank<(allow_rotation?3u:1u)) throw reject("observable_rank");
      const Eigen::Vector3d center=correction*nominal.translation(),rotation=step.delta.tail<3>()/.1;
      Eigen::Isometry3d update=Eigen::Isometry3d::Identity();
      if(rotation.norm()>1e-12) update.linear()=Eigen::AngleAxisd(rotation.norm(),rotation.normalized()).toRotationMatrix();
      update.translation()=center+step.delta.head<3>()-update.linear()*center;
      correction=update*correction;
      if((correction*nominal.translation()-nominal.translation()).norm()>max_translation_ ||
          Eigen::AngleAxisd(correction.linear()).angle()>max_rotation_) throw reject("correction_bounds");
      if(step.delta.norm()<1e-5) break;
    }
    check_measurement("model_final_evaluation");evaluate();
    const auto final_step=local_registration::icpStep(equations.h,equations.gradient,correction_mode_);rank=final_step.rank;
    if(equations.selected_matches<size_t(min_points_)) throw reject("final_selected_surface_support");
    if(rank<(allow_rotation?3u:1u)) throw reject("final_observable_rank");
    if(rms>max_rms_) throw reject("final_selected_surface_rms");
    if(overlap<.5) throw reject("final_selected_surface_overlap");
    for(size_t i=0;i<equations.faces.size();++i) {
      const auto& f=equations.faces[i];
      RCLCPP_INFO(node_->get_logger(),"[CUT LOCAL MODEL FACE] feature=%s face=%zu selected=%d samples=%zu matches=%zu unique=%zu active=%d rms_mm=%.3f",
          context.feature_id.c_str(),i,model_patch.faces[i].selected,f.samples,f.matches,f.unique,f.active,1000*f.rms);
      if(f.active && f.rms>max_rms_) throw reject("final_face_rms_"+std::to_string(i)+
          " offending_face_rms_m="+std::to_string(f.rms)+" face_limit_m="+std::to_string(max_rms_));
    }
    auto sides=std::make_shared<hb_perception::PointCloud>();
    auto observed_sides=std::make_shared<hb_perception::PointCloud>();std::set<size_t> used;
    for(const auto& sample:model_patch.samples) if(!model_patch.faces[sample.face].selected) {
      hb_perception::PointT p;p.getVector3fMap()=(correction*sample.point).cast<float>();sides->push_back(p);
    }
    for(const auto& m:matches) if(!model_patch.faces[m.face].selected && equations.faces[m.face].active && used.insert(m.observed_index).second)
      observed_sides->push_back(target->at(m.observed_index));
    publishCloud("model_side_cloud",sides,boundary);publishCloud("matched_side_cloud",observed_sides,boundary);
    const Eigen::Vector3d tangent=correction.linear()*nominal.linear()*Eigen::Vector3d((b-a).normalized().x(),(b-a).normalized().y(),0);
    const Eigen::Vector3d axial=correction.linear()*nominal.linear()*Eigen::Vector3d::UnitZ();
    const Eigen::Matrix3d information=equations.h.topLeftCorner<3,3>();
    const double tangent_information=tangent.dot(information*tangent),axial_information=axial.dot(information*axial);
    const double lateral_support=local_registration::translationDirectionSupport(equations.h,tangent);
    std::ostringstream detail;detail << " side_faces=" << equations.side_faces << " side_matches=" << equations.side_matches
        << " side_rms_mm=" << 1000*equations.side_rms << " cross_feature_information=" << tangent_information
        << " axial_information=" << axial_information << " cross_feature_observed_fraction=" << lateral_support
        << " lateral_supported=" << (lateral_support>.9)
        << " axial_translation_supported=0";
    strategy_detail=detail.str();
    RCLCPP_INFO(node_->get_logger(),"[CUT LOCAL MODEL] feature=%s%s; geometry normals determine observability, no crop-edge constraints",
        context.feature_id.c_str(),strategy_detail.c_str());
  } else {
  check_measurement("normal_estimation");
  pcl::NormalEstimation<hb_perception::PointT,pcl::Normal> normals;
  normals.setInputCloud(target);normals.setKSearch(15);
  pcl::PointCloud<pcl::Normal> normal;normals.compute(normal);
  pcl::KdTreeFLANN<hb_perception::PointT> tree;tree.setInputCloud(target);
  std::vector<int> index(1);std::vector<float> distance(1);
  const unsigned minimum_rank=allow_rotation ? 3u : 1u;
  const auto fit_failure=[&](const std::string& reason,size_t matched) {
    std::ostringstream detail;
    detail << "Local fit rejected: failed=" << reason << " mode="
        << local_registration::correctionModeName(correction_mode_) << " feature=" << context.feature_id
        << " matched=" << matched << " min_matches=" << min_points_ << " source_voxels=" << source->size()
        << " observed_voxels=" << target->size() << " correspondence_limit_m=" << correspondence_
        << " rank=" << rank << " min_rank=" << minimum_rank << " rms_m=" << rms << " rms_limit_m=" << max_rms_
        << " overlap=" << overlap << " min_overlap=0.5 displacement_m="
        << (correction*nominal.translation()-nominal.translation()).norm() << " displacement_limit_m=" << max_translation_
        << " rotation_rad=" << Eigen::AngleAxisd(correction.linear()).angle() << " rotation_limit_rad=" << max_rotation_;
    publishCloud("aligned_cloud",transformed(source,correction),boundary);
    publishStatus("FIT_REJECTED accepted=0 "+detail.str());
    RCLCPP_ERROR(node_->get_logger(),"[CUT LOCAL FIT] %s",detail.str().c_str());
    return LocalFitRejected(detail.str());
  };
  for(int iteration=0;iteration<30;++iteration) {
    check_measurement("icp");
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
    const auto step=local_registration::icpStep(h,gradient,correction_mode_);rank=step.rank;
    if(rank<minimum_rank) throw fit_failure("observable_rank",matched);
    const Eigen::Vector3d rotation=step.delta.tail<3>()/0.1;
    Eigen::Isometry3d update=Eigen::Isometry3d::Identity();
    if(rotation.norm()>1e-12) update.linear()=Eigen::AngleAxisd(rotation.norm(),rotation.normalized()).toRotationMatrix();
    update.translation()=center+step.delta.head<3>()-update.linear()*center;
    correction=update*correction;
    if((correction*nominal.translation()-nominal.translation()).norm()>max_translation_ ||
        Eigen::AngleAxisd(correction.linear()).angle()>max_rotation_) throw fit_failure("correction_bounds",matched);
    if(step.delta.norm()<1e-5) break;
  }
  check_measurement("icp_final_evaluation");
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
  }
  check_measurement("measurement_complete");
  context.context_id=context.source_plan_id+"/local_"+std::to_string(node_->now().nanoseconds());
  context.header.stamp=node_->now();context.localized=true;context.observable_rank=rank;
  context.rms_m=rms;context.overlap=overlap;context.correction=tf2::eigenToTransform(correction).transform;
  context.estimate.pose=tf2::toMsg(correction*nominal);
  publishCloud("aligned_cloud",transformed(source,correction),boundary);
  std::ostringstream accepted;
  accepted << "ACCEPTED accepted=1 feature=" << context.feature_id << " context=" << context.context_id
      << " strategy=" << registration_strategy_
      << " correction_mode=" << static_cast<int>(correction_mode_) << " mode="
      << local_registration::correctionModeName(correction_mode_) << " rank=" << rank
      << " allowed_dofs=" << local_registration::correctionDofs(correction_mode_)
      << " translation_xyz_m=[" << correction.translation().transpose() << "]"
      << " rotation_rad=" << Eigen::AngleAxisd(correction.linear()).angle()
      << " rms_m=" << rms << " overlap=" << overlap << strategy_detail << " " << coverage.detail();
  publishStatus(accepted.str());
  RCLCPP_INFO(node_->get_logger(),"[CUT LOCAL FIT] feature=%s context=%s correction_mode=%d mode=%s frames=%d prior=%d rank=%u/%u rms_mm=%.3f overlap=%.3f translation_xyz_mm=[%.3f %.3f %.3f] displacement_mm=%.3f rotation_deg=%.3f; weak directions retain prior",
      context.feature_id.c_str(),context.context_id.c_str(),static_cast<int>(correction_mode_),
      local_registration::correctionModeName(correction_mode_),frames,context.attitude_prior_used,rank,
      local_registration::correctionDofs(correction_mode_),rms*1000,overlap,
      correction.translation().x()*1000,correction.translation().y()*1000,correction.translation().z()*1000,
      (correction*nominal.translation()-nominal.translation()).norm()*1000,Eigen::AngleAxisd(correction.linear()).angle()*180/M_PI);
  return context;
}

motion::ExecutableCut CutRelocalizer::adapt(const motion::ExecutableCut& nominal,const StationPlan& saved_station,CutLocalContext& c,
    const planning_scene::PlanningSceneConstPtr& baseline,const std::function<bool()>& canceled) {
  auto result=nominal;
  // Use the saved intrinsics and station pose; no new RGB-D/TF handoff.
  const auto& info=saved_station.camera_info;
  const hb_perception::RawCameraProjection projection(info);
  Eigen::Isometry3d world_from_cut,optical;tf2::fromMsg(c.estimate.pose,world_from_cut);tf2::fromMsg(c.optical_pose,optical);
  const auto& material=saved_station.feature;
  const Eigen::Vector3d a=world_from_cut*Eigen::Vector3d(material.start.x(),material.start.y(),0);
  const Eigen::Vector3d b=world_from_cut*Eigen::Vector3d(material.end.x(),material.end.y(),0);
  const Eigen::Vector3d normal=world_from_cut.linear()*Eigen::Vector3d(material.outward_normal.x(),material.outward_normal.y(),0);
  InspectionViewPolicy policy;policy.max_angle_rad=parameter<double>(node_,"relocalization.station_view_tilt_rad",0.2617993877991494);
  const auto view=checkInspectionView(optical,a,b,normal,world_from_cut.linear().col(2),
      info.width,info.height,policy,[&](const auto& p){return projection.project(p);},true);
  RCLCPP_INFO(node_->get_logger(),"[CUT SAVED VIEW CHECK] feature=%s incidence_policy=retain_planned axis_deg=%.3f incidence_deg=%.3f limit_deg=%.3f framed=%zu/%zu pixel_margin=%.2f result=%s",
      c.feature_id.c_str(),view.axis_angle_rad*180/M_PI,view.incidence_rad*180/M_PI,policy.max_angle_rad*180/M_PI,
      view.visible,view.required,view.pixel_margin,view?"accepted":view.failed.c_str());
  if(!view) throw std::runtime_error("stage=corrected_station_view predicate="+view.failed);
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
  // Rejoin the established route at its ORIGINAL retract. Only the short
  // corrected->nominal connector is new; never rediscover the station branch.
  const auto nominal_exit=last(nominal.process.retract);
  const auto& retained=saved_station.exit_to_station;
  if(jointMax(first(retained),nominal_exit,jmg)>1e-5 ||
      jointMax(last(retained),station,jmg)>1e-5)
    throw std::runtime_error("stage=station_return predicate=retained_retract_station_endpoints");
  if(!transitPathValid(retained,baseline,c,true))
    throw std::runtime_error("stage=station_return predicate=retained_nominal_retract_to_station_scene");
  const auto connector=jointMax(exit,nominal_exit,jmg)<1e-6 ?
      transit(exit,nominal_exit,scene,canceled) :
      plan(exit,nominal_exit,motion::workpieceTransitScene(scene,
          node_->get_parameter("transit.workpiece_clearance_m").as_double()),"PTP",velocity_,acceleration_,canceled);
  result.transit_out=joinStationPlans(connector,retained);
  RCLCPP_INFO(node_->get_logger(),
      "[CUT STATION RETURN] feature=%s route=corrected_retract->nominal_retract->saved_station connector_tcp_mm=%.3f connector_max_joint_rad=%.6f retained_points=%zu",
      c.feature_id.c_str(),1000*(exit.getGlobalLinkTransform(group_.getEndEffectorLink()).translation()-
      nominal_exit.getGlobalLinkTransform(group_.getEndEffectorLink()).translation()).norm(),
      jointMax(exit,nominal_exit,jmg),retained.trajectory_.joint_trajectory.points.size());
  // Inspection still returns home after acquisition. Check that retained leg
  // NOW, before cut approval; the opposite original home route is an existing
  // bounded alternative, not a fresh unconstrained planning problem.
  Plan home;home.start_state_=c.home_start;home.trajectory_=c.home_trajectory;
  if(!transitPathValid(home,baseline,c,true)) {
    Plan alternate;moveit::core::robotStateToRobotStateMsg(station,alternate.start_state_);
    alternate.trajectory_=motion::reverseStoppedTrajectory(saved_station.to_station.trajectory_);
    if(!transitPathValid(alternate,baseline,c,true))
      throw std::runtime_error("stage=inspection_return_home predicate=both_retained_home_routes_invalid_after_correction");
    home=std::move(alternate);
    RCLCPP_INFO(node_->get_logger(),"[CUT STATION RETURN] inspection_home_route=reverse_original_home_to_station");
  }
  auto expected_home=station;expected_home.setToDefaultValues(jmg,inspection_home_state_);expected_home.update();
  std::string home_endpoints;
  if(!motion::checkStoredRouteEndpoints(home.trajectory_,station,expected_home,group_name_,home_endpoints))
    throw std::runtime_error("stage=inspection_return_home "+home_endpoints);
  RCLCPP_INFO(node_->get_logger(),"[CUT HOME ROUTE CHECK] feature=%s context=%s home=%s %s",
      c.feature_id.c_str(),c.context_id.c_str(),inspection_home_state_.c_str(),home_endpoints.c_str());
  c.home_start=home.start_state_;c.home_trajectory=home.trajectory_;
  std::vector<double> branch_low,branch_high;
  station.copyJointGroupPositions(jmg,branch_low);branch_high=branch_low;
  for(const auto* p:{&nominal.process.approach,&nominal.process.cut,&nominal.process.retract}) {
    auto state=first(*p);
    for(const auto& point:p->trajectory_.joint_trajectory.points) {
      for(size_t j=0;j<p->trajectory_.joint_trajectory.joint_names.size();++j)
        state.setVariablePosition(p->trajectory_.joint_trajectory.joint_names[j],point.positions.at(j));
      std::vector<double> q;state.copyJointGroupPositions(jmg,q);
      for(size_t j=0;j<q.size();++j) {branch_low[j]=std::min(branch_low[j],q[j]);branch_high[j]=std::max(branch_high[j],q[j]);}
    }
  }
  // Verify branch proximity over EVERY generated waypoint, including the short
  // station edges; a planner may not take an unseen detour between close ends.
  for(const auto* p:{&result.transit_in,&result.process.approach,&result.process.cut,&result.process.retract,&*result.transit_out}) {
    auto state=first(*p);
    for(const auto& point:p->trajectory_.joint_trajectory.points) {
      for(size_t j=0;j<p->trajectory_.joint_trajectory.joint_names.size();++j)
        state.setVariablePosition(p->trajectory_.joint_trajectory.joint_names[j],point.positions[j]);
      std::vector<double> q;state.copyJointGroupPositions(jmg,q);
      if(cutStationBranchDistance(q,branch_low,branch_high)>station_radius_+adapt_radius_)
        throw std::runtime_error("Adapted path leaves established cut/station joint envelope");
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
  prepareLaserStation(c,saved_station.feature,station,entry,exit,baseline,canceled);
  return result;
}
} // namespace hb_robot_skills
