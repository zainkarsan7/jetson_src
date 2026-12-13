#pragma once
#include "hb_robot_skills/local_cut_scene.hpp"
#include <hb_robot_interfaces/msg/workpiece_reference.hpp>
#include <hb_robot_interfaces/msg/inspection_laser_route.hpp>
#include "hb_robot_skills/motion/cut_planner.hpp"
#include "hb_robot_perception/cropped_rgbd_acquisition.hpp"
#include "hb_robot_skills/isolated_callback_node.hpp"
#include "hb_robot_skills/stationary_platform_guard.hpp"
#include "hb_robot_skills/private_scene_planner.hpp"
#include "hb_robot_skills/laser_planning_diagnostics.hpp"
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <map>
#include <mutex>

namespace hb_robot_skills {
class LocalFitRejected : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};
struct LaserLineConfig;
struct LaserSweepPlan;
struct LaserStationSearch;
namespace local_registration { enum class CorrectionMode; }
class CutRelocalizer {
public:
  using Group = moveit::planning_interface::MoveGroupInterface;
  using Plan = Group::Plan;
  using State = moveit::core::RobotState;
  struct StationPlan {
    CutLocalContext context;
    Plan to_station;
    Plan station_to_entry;
    Plan exit_to_station;
    hb_perception::ProfileCutFeature feature;
    sensor_msgs::msg::CameraInfo camera_info;
    std::optional<geometry_msgs::msg::QuaternionStamped> baseline_attitude;
  };
  // Explicit offline input, not a ROS parameter that can disable production
  // supervision. Used only by the standalone planning debugger.
  struct PlanningInputs {
    sensor_msgs::msg::CameraInfo camera_info;
    Eigen::Isometry3d link_from_optical=Eigen::Isometry3d::Identity();
  };
  CutRelocalizer(const rclcpp::Node::SharedPtr& node, Group& group,
                double velocity, double acceleration,
                std::optional<PlanningInputs> planning_inputs=std::nullopt);
  using StationObserver=std::function<void(const State&,const std::string&,const std::string&)>;
  void setPlanningObservers(StationObserver station, LaserSweepObserver laser,
      std::function<void(const hb_robot_interfaces::msg::InspectionLaserRoute&)> route) {
    station_observer_=std::move(station);laser_observer_=std::move(laser);route_observer_=std::move(route);
  }
  ~CutRelocalizer();
  using MeasurementToken = StationaryPlatformHistory::Token;
  MeasurementToken stationarySession() const;
  void awaitStationarySupervision(MeasurementToken&, const std::function<bool()>& canceled);
  void checkStationarySupervision(const MeasurementToken&, const char* stage) const;
  StationPlan planStation(const motion::ExecutableCut& cut,
      const hb_perception::ProfileModel& geometry,
      const hb_robot_interfaces::msg::ProfileEstimate& estimate,
      const hb_robot::recovery::State& baseline, const std::string& cut_id,
      const std::string& plan_id, const planning_scene::PlanningSceneConstPtr& scene,
      const std::function<bool()>& canceled);
  CutLocalContext measure(const StationPlan& station,
      const hb_robot_interfaces::msg::WorkpieceReference& reference,
      const hb_perception::ProfileModel& geometry, const MeasurementToken& token,
      const std::function<bool()>& canceled);
  motion::ExecutableCut adapt(const motion::ExecutableCut& nominal,
      const StationPlan& station, CutLocalContext& context, const planning_scene::PlanningSceneConstPtr& scene,
      const std::function<bool()>& canceled);
  Plan transit(const State& from, const State& to,
      const planning_scene::PlanningSceneConstPtr& scene,
      const std::function<bool()>& canceled);
  bool pathValid(const Plan& plan, const planning_scene::PlanningSceneConstPtr& baseline,
                 const CutLocalContext& context, bool conservative=false) const;
  bool transitPathValid(const Plan& plan, const planning_scene::PlanningSceneConstPtr& baseline,
                 const CutLocalContext& context, bool conservative=false) const;
  void rememberReference(const hb_robot_interfaces::msg::WorkpieceReference& reference);
private:
  std::optional<PlanningInputs> planning_inputs_;
  StationObserver station_observer_;
  LaserSweepObserver laser_observer_;
  std::function<void(const hb_robot_interfaces::msg::InspectionLaserRoute&)> route_observer_;
  void prepareLaserStation(const CutLocalContext&,const hb_perception::ProfileCutFeature&,
      const State& station,const State& entry,const State& exit,
      const planning_scene::PlanningSceneConstPtr& baseline,const std::function<bool()>& canceled);
  void publishLaserStation(const LaserSweepPlan&,const CutLocalContext&,const State&,
      const planning_scene::PlanningSceneConstPtr&);
  void searchLaserFirst(const hb_perception::ProfileCutFeature&,const hb_robot_interfaces::msg::ProfileEstimate&,
      const State&,const State&,const State&,const planning_scene::PlanningSceneConstPtr&,
      const LaserStationSearch&,const std::function<bool()>&);
  Plan plan(const State&, const State&, const planning_scene::PlanningSceneConstPtr&,
            const std::string& planner, double velocity, double acceleration,
            const std::function<bool()>& canceled);
  State first(const Plan&) const;
  State last(const Plan&) const;
  std::optional<geometry_msgs::msg::QuaternionStamped> attitude() const;
  void publishCloud(const std::string& name,const hb_perception::PointCloud::ConstPtr& cloud,
                    const rclcpp::Time& stamp);
  void publishStatus(const std::string& text);
  rclcpp::Node::SharedPtr node_;
  Group& group_;
  std::string group_name_, camera_, frame_, attitude_frame_, inspection_home_state_;
  double velocity_, acceleration_, standoff_, station_radius_, adapt_radius_;
  double max_translation_, max_rotation_, max_rms_, correspondence_, capture_timeout_;
  double transit_budget_s_;
  bool laser_required_=false;
  double laser_planning_budget_s_=20.;
  std::unique_ptr<LaserLineConfig> laser_config_;
  rclcpp::Publisher<hb_robot_interfaces::msg::InspectionLaserRoute>::SharedPtr laser_route_pub_;
  int capture_frames_, min_capture_frames_, min_points_;
  double axial_half_band_, reference_margin_, observed_margin_;
  bool use_attitude_, require_attitude_;
  local_registration::CorrectionMode correction_mode_;
  std::string registration_strategy_;
  double model_spacing_, adjoining_extent_, model_normal_angle_;
  int model_min_unique_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  std::unique_ptr<hb_perception::CroppedRGBDAcquisition> rgbd_;
  std::unique_ptr<IsolatedCallbackNode> platform_receiver_;
  std::unique_ptr<StationaryPlatformMonitor> platform_monitor_;
  std::map<std::string, planning_pipeline::PlanningPipelinePtr> pipelines_;
  std::unique_ptr<PrivateScenePlanner> transit_planner_;
  rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr attitude_sub_;
  mutable std::mutex attitude_mutex_;
  std::optional<geometry_msgs::msg::QuaternionStamped> attitude_, reference_attitude_;
  std::string attitude_reference_id_;
  std::map<std::string,rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> cloud_pubs_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
};
} // namespace hb_robot_skills
