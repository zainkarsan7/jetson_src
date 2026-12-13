#include "hb_robot_skills/scene_refresh_retry.hpp"
#include "hb_robot_skills/inspection_home.hpp"
#include "hb_robot_skills/cut_transit_parameters.hpp"
#include "hb_robot_skills/planning_pipeline_parameters.hpp"
#include "hb_robot_skills/motion/checked_joint_path.hpp"
#include "hb_robot_skills/service_reply_timing.hpp"
#include "hb_robot_skills/flap_command_wait.hpp"
#include "hb_robot_skills/motion/trajectory_splice.hpp"
#include "hb_robot_skills/motion/saved_home_route.hpp"
#include "hb_robot_skills/motion/feature_process_params.hpp"
#include "hb_robot_skills/motion/named_cut_posture.hpp"
#include "hb_robot_skills/motion/transit_planner.hpp"
#include <set>
#include <cstdint>
#include <future>
#include "hb_robot_skills/cut_profile_server.hpp"
#include "hb_robot_skills/kerf_depth_profile.hpp"
#include <chrono>
#include <thread>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>
#include "hb_robot_skills/workpiece_commit_validation.hpp"
#include "rclcpp/rclcpp.hpp"
#include <tf2_eigen/tf2_eigen.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/kinematic_constraints/kinematic_constraint.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/trajectory_processing/ruckig_traj_smoothing.h>


using namespace std::chrono_literals;

namespace hb_robot_skills{

namespace {
// Local to the planning worker: recovery/height callbacks never inherit it.
class PlanningCanceled final : public std::runtime_error {
public:
    PlanningCanceled() : std::runtime_error("Cut planning canceled before execution") {}
};
thread_local std::function<bool()> planning_canceled;
class PlanningCancellationScope {
public:
    explicit PlanningCancellationScope(std::function<bool()> canceled)
        : previous_(std::move(planning_canceled)) {
        planning_canceled = std::move(canceled);
    }
    ~PlanningCancellationScope() { planning_canceled = std::move(previous_); }
    PlanningCancellationScope(const PlanningCancellationScope&) = delete;
    PlanningCancellationScope& operator=(const PlanningCancellationScope&) = delete;
    void clear() { planning_canceled = {}; }
private:
    std::function<bool()> previous_;
};
void checkPlanningCancellation() {
    if (planning_canceled && planning_canceled()) throw PlanningCanceled();
}


} // namespace


    CutProfileServer::CutProfileServer(const rclcpp::NodeOptions &options):Node("cut_profile_server",options){
        if(!has_parameter("planning_group")){
            planning_group_ = declare_parameter<std::string>("planning_group", "manipulator");
        }
        get_parameter("planning_group",planning_group_);
        inspection_home_state_ = inspectionHomeParameter(*this);
        if(!has_parameter("planning.scene_refresh_attempts")) declare_parameter<int>("planning.scene_refresh_attempts",3);
        if(!has_parameter("planning.scene_refresh_retry_delay_ms")) declare_parameter<int>("planning.scene_refresh_retry_delay_ms",250);
        SceneRefreshPolicy{static_cast<int>(get_parameter("planning.scene_refresh_attempts").as_int()),
            std::chrono::milliseconds(get_parameter("planning.scene_refresh_retry_delay_ms").as_int())}.validate();
        if (!has_parameter("cut_speed_m_s"))
            declare_parameter<double>("cut_speed_m_s", cut_process_params_.cut_speed_m_s);
        cut_process_params_.cut_speed_m_s = get_parameter("cut_speed_m_s").as_double();
        if (!has_parameter("web_cut_speed_m_s"))
            declare_parameter<double>("web_cut_speed_m_s", web_cut_speed_m_s_);
        web_cut_speed_m_s_ = get_parameter("web_cut_speed_m_s").as_double();
        for(const auto& item:std::vector<std::pair<std::string,double*>>{
            {"flange_lead_out_m",&cut_process_params_.flange_lead_out_m},
            {"flange_lead_in_m",&cut_process_params_.flange_lead_in_m},
            {"flange_back_cut_m",&cut_process_params_.flange_back_cut_m},
            {"flange_retry_extra_inboard_m",&cut_process_params_.flange_retry_extra_inboard_m}}) {
          if(!has_parameter(item.first)) declare_parameter<double>(item.first,*item.second);
          *item.second=get_parameter(item.first).as_double();
          if(!std::isfinite(*item.second) || *item.second<0 || *item.second>0.02)
            throw std::invalid_argument(item.first+" must be in [0, 0.02] metres");
        }
        if(!has_parameter("flange_back_cut_enabled")) declare_parameter<bool>("flange_back_cut_enabled",true);
        cut_process_params_.flange_back_cut_enabled=get_parameter("flange_back_cut_enabled").as_bool();
        RCLCPP_INFO(get_logger(),"[FLANGE ENTRY CONFIG] inboard_mm=%.3f back_cut_enabled=%d back_cut_mm=%.3f reentry_extra_mm=%.3f max_retries=1; retry=forward_only, no_intermediate_inspection",
            1000*cut_process_params_.flange_lead_in_m,int(cut_process_params_.flange_back_cut_enabled),
            1000*cut_process_params_.flange_back_cut_m,1000*cut_process_params_.flange_retry_extra_inboard_m);
        RCLCPP_INFO(get_logger(),"[FLANGE TAIL CONFIG] extension_mm=%.3f return=torch_OFF_height_HOME; terminal arc loss ends tail, not proof of edge clearance",1000*cut_process_params_.flange_lead_out_m);
        // makeLinPlan uses Pilz's configured 1 m/s maximum to convert to scaling.
        for (const auto& setting : std::vector<std::pair<std::string, double>>{
            {"cut_speed_m_s", cut_process_params_.cut_speed_m_s},
            {"web_cut_speed_m_s", web_cut_speed_m_s_}})
            if (!std::isfinite(setting.second) || setting.second <= 0.0 || setting.second > 1.0)
                throw std::invalid_argument(setting.first + " must be finite and in (0, 1] m/s");
        RCLCPP_INFO(get_logger(), "[CUT PROCESS CONFIG] cut_speed_m_s=%.6f (%.3f mm/s) web_cut_speed_m_s=%.6f (%.3f mm/s); startup settings retained by new plans and recuts",
                    cut_process_params_.cut_speed_m_s, 1000.0 * cut_process_params_.cut_speed_m_s,
                    web_cut_speed_m_s_, 1000.0 * web_cut_speed_m_s_);
        
        if(!has_parameter("plasma_link")){
            plasma_link_ = declare_parameter<std::string>("plasma_link","ur10e_torch_link");
        }
        get_parameter("plasma_link",plasma_link_);
        if(!has_parameter("planning_time")){
            planning_time_ = declare_parameter<double>("planning_time",5.0);
        }
        get_parameter("planning_time",planning_time_);

         if(!has_parameter("task_state_timeout_ms")){
            task_state_timeout_ms_ = declare_parameter<int>("task_state_timeout_ms",1000);
        }
        get_parameter("task_state_timeout_ms",task_state_timeout_ms_);
        

        if(!has_parameter("require_plan_approval")){
            require_plan_approval_ = declare_parameter<bool>("require_plan_approval",true);
        }
        get_parameter("require_plan_approval",require_plan_approval_);

        if(!has_parameter("skip_cutting_motion")){
            skip_motion_ = declare_parameter<bool>("skip_cutting_motion",false);
        }
        get_parameter("skip_cutting_motion",skip_motion_);

         if(!has_parameter("transit.velocity_scaling")){
        transit_velocity_scaling_ =
            declare_parameter<double>(
                "transit.velocity_scaling", 0.05);
            }
        get_parameter("transit.velocity_scaling",transit_velocity_scaling_);
        
         if(!has_parameter("transit.acceleration_scaling")){
        transit_acceleration_scaling_ =
            declare_parameter<double>(
                "transit.acceleration_scaling", 0.01);
            }
        get_parameter("transit.acceleration_scaling",transit_acceleration_scaling_);

        const auto transit_search=cutTransitSearchParameters(*this);
        std::ostringstream fallback_names;
        for(const auto& name:transit_search.fallback_planners) fallback_names << name << ' ';
        RCLCPP_INFO(get_logger(),
            "[CUT TRANSIT CONFIG] fallbacks=[%s] ptp_s=%.2f guided_ptp_s=%.2f bridge_rrt_s=%.2f bridge_bitrrt_s=%.2f "
            "IK=%u PTP=%u waypoints=%u ik_s=%.3f lift_m=%.3f lateral_m=%.3f position_tolerance_m=%.3f lateral_samples=early; joint/collision bounds unchanged",
            fallback_names.str().c_str(),transit_search.direct_ptp_time_s,transit_search.guided_ptp_time_s,
            transit_search.guided_bridge_rrtconnect_time_s,transit_search.guided_bridge_bitrrt_time_s,
            transit_search.guided_max_ik_calls,transit_search.guided_max_ptp_calls,transit_search.guided_max_waypoints,
            transit_search.guided_ik_timeout_s,transit_search.guided_lift_m,transit_search.guided_lateral_m,
            transit_search.guided_position_tolerance_m);

        // A restarted cutting server must not reuse an earlier evidence epoch.
        execution_version_=static_cast<uint64_t>(now().nanoseconds());
        if(!has_parameter("enable_cutting_process")){
            process_enabled_=declare_parameter<bool>("enable_cutting_process",false);
        }
        get_parameter("enable_cutting_process",process_enabled_);
        if (!has_parameter("flap_travel_ms")) declare_parameter<int>("flap_travel_ms", 500);
        flap_travel_time_ = std::chrono::milliseconds(get_parameter("flap_travel_ms").as_int());
        if (flap_travel_time_.count() < 0) throw std::invalid_argument("flap_travel_ms must be nonnegative");
        flap_reply_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        flap_client_ = create_client<std_srvs::srv::SetBool>(
            "/camera_flap/set_closed", rmw_qos_profile_services_default, flap_reply_group_);
        task_sub_=create_subscription<TaskState>("/task_state",rclcpp::QoS(1).transient_local(),
          [this](TaskState::ConstSharedPtr msg) {std::lock_guard<std::mutex> lock(task_mutex_);
            task_state_=*msg;task_received_=std::chrono::steady_clock::now();});
        if(!has_parameter("kerf_process_recording")) declare_parameter<bool>("kerf_process_recording",true);
        kerf_process_recording_=get_parameter("kerf_process_recording").as_bool();
        kerf_process_pub_=create_publisher<hb_robot_interfaces::msg::KerfProcessHistory>(
            "/cut_profile/kerf_process_history",rclcpp::QoS(16).best_effort().transient_local());
        execution_pub_=create_publisher<std_msgs::msg::UInt64>(
          "/cut_profile/execution_version",rclcpp::QoS(1).transient_local());
        supervision_timer_=create_wall_timer(20ms,[this]{
          superviseHeight();
          if(localization_motion_active_) {
            const auto failure=relocalizationMotionFailure(execution_state_);
            if(!failure.empty() && latchObservedMotionStop("relocalization_hardware_or_authorization_lost")) {
              RCLCPP_ERROR(get_logger(),"[RELOCALIZE GUARD FAILED] stage=active_station_motion %s",failure.c_str());
              if(move_group_) move_group_->stop();
              if(torch_controller_) torch_controller_->requestOutputOff();
              approval_cv_.notify_all();
            }
          }
          if(retreat_active_) {

            TaskState state;
            {
                std::lock_guard<std::mutex> lock(task_mutex_);
                state=task_state_;
              if(std::chrono::steady_clock::now()-task_received_>std::chrono::milliseconds(task_state_timeout_ms_)) state.supervision_valid=false;
            }
            const auto t=torch_controller_->snapshot();
            if(!state.supervision_valid || !state.imu_stable || !state.workpiece_pose_valid ||
               state.motion_fault_active || !torch_controller_->hasFreshIO() ||
               t.output_on!=std::optional<bool>(false) ||
               t.transfer_detected!=std::optional<bool>(false) ||
               !hb_robot::recovery::sameVersions(state,execution_state_)) {
              cut_stop_requested_=true;
              torch_controller_->emergencyShutdown("Retreat supervision lost");
              if(move_group_) move_group_->stop();
            }
          }
                    if (recovery_motion_active_.load()) {
                const bool torch_present = bool(torch_controller_);
                const bool io_fresh = torch_present && torch_controller_->hasFreshIO();
                const bool torch_fault = !torch_present || torch_controller_->hasFault();
                std::optional<bool> output, transfer;
                if (torch_present) {
                    const auto t = torch_controller_->snapshot();
                    output = t.output_on;
                    transfer = t.transfer_detected;
                }
                const bool off_confirmed = io_fresh && !torch_fault &&
                    output == std::optional<bool>(false) &&
                    transfer == std::optional<bool>(false);
                // Preserve the existing HOME predicate, including configuration
                // checks in the deployed height implementation.
                const bool height_ready = heightAtHomeAndReady(false);
                const auto task = taskStateFreshness();
                const bool geometry_ok = hb_robot::recovery::geometryPermitted(task.state);
                const bool versions_match = hb_robot::recovery::sameVersions(
                    task.state, execution_state_);
                const bool environment_match = task.state.cut_environment_id ==
                    execution_state_.cut_environment_id;
                const bool reference_match = task.state.scene_id == execution_state_.scene_id;

                if ((!off_confirmed || !height_ready || !task.fresh ||
                     !geometry_ok || !versions_match || !environment_match || !reference_match) &&
                    latchObservedMotionStop("recovery_hardware_or_authorization_lost")) {
                    // Latch once, then request the stop once. Further failing
                    // 20 ms ticks must not flood SetIO and MoveIt cancellation.
                    // Explicit containment/stop requests remain independent.
                    if (torch_controller_) torch_controller_->requestOutputOff();
                    if (move_group_) move_group_->stop();

                    // These gate values are the ones that triggered the latch.
                    // The height detail is sampled afterwards and labelled as
                    // such; it cannot retrospectively prove the failed gate safe.
                    const auto h = heightSnapshot();
                    const auto sampled_at = HeightClock::now();
                    const double height_age_ms = h.received == HeightClock::time_point{} ? -1.0 :
                        std::chrono::duration<double, std::milli>(sampled_at - h.received).count();
                    std::ostringstream detail;
                    detail << "off_confirmed=" << off_confirmed
                        << " torch_present=" << torch_present << " io_fresh=" << io_fresh
                        << " torch_fault=" << torch_fault
                        << " output=" << (output ? int(*output) : -1)
                        << " transfer=" << (transfer ? int(*transfer) : -1)
                        << " height_ready=" << height_ready
                        << " task_received=" << task.received << " task_fresh=" << task.fresh
                        << " task_age_ms=" << task.age_ms << " task_limit_ms=" << task_state_timeout_ms_
                        << " geometry_ok=" << geometry_ok << " versions_match=" << versions_match
                        << " environment_match=" << environment_match
                        << " supervision=" << task.state.supervision_valid << " imu=" << task.state.imu_stable
                        << " scene_valid=" << task.state.scene_valid << " pose_valid=" << task.state.workpiece_pose_valid
                        << " motion_fault=" << task.state.motion_fault_active
                        << " process_fault=" << task.state.process_fault_active
                        << " geometry=" << task.state.geometry_version << '/' << execution_state_.geometry_version
                        << " pose=" << task.state.pose_version << '/' << execution_state_.pose_version
                        << " scene=" << task.state.scene_version << '/' << execution_state_.scene_version
                        << " reference='" << task.state.scene_id << "'/'" << execution_state_.scene_id
                        << "' environment='" << task.state.cut_environment_id << "'/'"
                        << execution_state_.cut_environment_id << "'"
                        << " height_sample_after_stop={state=" << h.state << " age_ms=" << height_age_ms
                        << " limit_ms=" << height_status_timeout_ms_ << " position=" << h.position
                        << " switch=" << h.switch_active << " fault=" << h.fault
                        << " referenced=" << h.referenced << " configured=" << h.configured
                        << " tracking=" << h.tracking << " session=" << h.session << '}';
                    RCLCPP_ERROR(get_logger(), "[RECOVERY GUARD FAILED] stage=active_motion %s",
                        detail.str().c_str());
                }
            }

        
        
        if (!motion_active_)
            return;



        const auto task = taskStateFreshness();

        const bool geometry_ok =
            hb_robot::recovery::geometryPermitted(task.state);

        const bool permitted =
            task.fresh && geometry_ok;

        const bool versions_match =
            hb_robot::recovery::sameVersions(
                task.state, execution_state_) &&
            task.state.scene_id == execution_state_.scene_id &&
            task.state.cut_environment_id == execution_state_.cut_environment_id;

        if (!permitted || !versions_match)
        {
             
            
            if (latchObservedMotionStop("supervision_fault")) {
                RCLCPP_ERROR(
            get_logger(),
            "Execution supervision lost: "
            "task_received=%d task_fresh=%d "
            "task_age_ms=%.1f "
            "geometry_ok=%d versions_match=%d "
            "scene_valid=%d pose_valid=%d "
            "supervision_valid=%d imu_stable=%d "
            "motion_fault=%d process_fault=%d "
            "geometry=%llu/%llu "
            "pose=%llu/%llu "
            "scene=%llu/%llu",
            int(task.received),
            int(task.fresh),
            task.age_ms,
            int(geometry_ok),
            int(versions_match),
            int(task.state.scene_valid),
            int(task.state.workpiece_pose_valid),
            int(task.state.supervision_valid),
            int(task.state.imu_stable),
            int(task.state.motion_fault_active),
            int(task.state.process_fault_active),
            static_cast<unsigned long long>(
                task.state.geometry_version),
            static_cast<unsigned long long>(
                execution_state_.geometry_version),
            static_cast<unsigned long long>(
                task.state.pose_version),
            static_cast<unsigned long long>(
                execution_state_.pose_version),
            static_cast<unsigned long long>(
                task.state.scene_version),
            static_cast<unsigned long long>(
                execution_state_.scene_version));
                
                
                RCLCPP_ERROR(
            get_logger(),
            "Execution supervision lost, stopping motion");
                 if (torch_controller_)
                {
                    // Request OFF without inventing a process fault.
                    torch_controller_->requestOutputOff();
                }

                if (move_group_)
                    move_group_->stop();
                
            }
            
               



               
            
        }

        });

        recover_cut_server_ =
            rclcpp_action::create_server<RecoverCut>(
                this,
                "recover_cut",
                std::bind(
                    &CutProfileServer::handleRecoveryGoal,
                    this,
                    std::placeholders::_1,
                    std::placeholders::_2),
                std::bind(
                    &CutProfileServer::handleRecoveryCancel,
                    this,
                    std::placeholders::_1),
                std::bind(
                    &CutProfileServer::handleRecoveryAccepted,
                    this,
                    std::placeholders::_1));

        // Same recovery authorization/approval path; this endpoint is explicitly
        // limited to saved returns and never invokes a sampling planner.
        saved_home_server_=rclcpp_action::create_server<RecoverCut>(this,"recover_cut_to_home",
            [this](const auto& id,auto goal){return handleRecoveryGoal(id,goal);},
            [this](auto goal){return handleRecoveryCancel(goal);},
            [this](auto goal){startRecoveryWorker(goal,true);});

        using Escape=hb_robot_interfaces::action::Escape;
        escape_server_=rclcpp_action::create_server<Escape>(this,"escape",
          [this](const auto&,auto goal) {
            if(!std::isfinite(goal->retreat_distance) || goal->retreat_distance<0 ||
               goal->retreat_distance>0.10) return rclcpp_action::GoalResponse::REJECT;
            bool idle=false;
            if(!escape_busy_.compare_exchange_strong(idle,true)) return rclcpp_action::GoalResponse::REJECT;
            requestCutStop(); return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          },
          [this](auto){requestCutStop();return rclcpp_action::CancelResponse::ACCEPT;},
          [this](auto h){if(escape_worker_.joinable()) escape_worker_.join();
            escape_worker_=std::thread([this,h]{escape(h);escape_busy_=false;});});

        TorchIOConfig torch_config_;
        torch_config_.ignition_enabled=process_enabled_;
        if(!has_parameter("torch_io_reply_priority")) declare_parameter<int>("torch_io_reply_priority",10);
        torch_config_.io_reply_priority=get_parameter("torch_io_reply_priority").as_int();

        if(!has_parameter("torch_output_pin")){
            torch_config_.torch_output_pin = declare_parameter<int>("torch_output_pin",1);
        }
        torch_config_.torch_output_pin = get_parameter("torch_output_pin").as_int();
        
        
        if(!has_parameter("transfer_input_pin")){
            torch_config_.transfer_input_pin = declare_parameter<int>("transfer_input_pin",0);
        }
        torch_config_.transfer_input_pin = get_parameter("transfer_input_pin").as_int();

        if(!has_parameter("voltage_input_pin")){
            torch_config_.voltage_input_pin = declare_parameter<int>("voltage_input_pin",0);
        }
        torch_config_.voltage_input_pin = get_parameter("voltage_input_pin").as_int();


        torch_controller_ = std::make_unique<TorchController>(*this,torch_config_);
        torch_controller_->setEntryLossCallback([this]{stopFlangeBacktrack();});

        torch_controller_->setFaultCallback([this](const std::string& reason){
            RCLCPP_ERROR(get_logger(), "TORCH PROCESS FAULT %s", reason.c_str());
            latchMotionStop("torch_fault");
            if(move_group_) move_group_->stop();
                
        });

        workpiece_reference_sub_ =
            create_subscription<WorkpieceReference>(
                "/workpiece_reference/accepted",
                rclcpp::QoS(1).reliable().transient_local(),
                [this](WorkpieceReference::ConstSharedPtr msg)
                {
                    std::lock_guard<std::mutex> lock(
                        reference_mutex_);

                    latest_reference_ = *msg;
                    if(relocalizer_) relocalizer_->rememberReference(*msg);
                });
        approval_service_ = this->create_service<hb_robot_interfaces::srv::ApproveMotion>(
            "approve_cut_motion",
            std::bind(&CutProfileServer::handleApproval,this,
                std::placeholders::_1,std::placeholders::_2)
        );  

        clear_torch_fault_service_ = this->create_service<hb_robot_interfaces::srv::ClearTorchFault>(
            "/cut_profile/clear_torch_fault",
            std::bind(&CutProfileServer::handleTorchFault,this,
                std::placeholders::_1,std::placeholders::_2)
        );  

        action_server_ = rclcpp_action::create_server<CutProfile>(this,"cut_profile",
            std::bind(
            &CutProfileServer::handleGoal,
            this,
            std::placeholders::_1,std::placeholders::_2
            ),
        std::bind(
                &CutProfileServer::handleCancel,
                this,
                std::placeholders::_1
            ),
        std::bind(
                &CutProfileServer::handleAccepted,
                this,
                std::placeholders::_1
            ));


        initializeHeightInterface();
        // Read-only readiness; never resets faults, homes height or arms motion.
        recovery_ready_service_ = create_service<std_srvs::srv::Trigger>(
            "/cut_profile/recovery_ready",
            [this](std_srvs::srv::Trigger::Request::SharedPtr,
                   std_srvs::srv::Trigger::Response::SharedPtr reply) {
                reply->success = recoveryHardwareReady();
                reply->message = reply->success ? "Torch OFF and height HOME confirmed" :
                    "Waiting for fresh torch OFF/no transfer/no fault and referenced height HOME";
            });

        auto estimate_qos = rclcpp::QoS(1).reliable().transient_local();

        

        // profile_estimate_sub_ = create_subscription<hb_robot_interfaces::msg::ProfileEstimate>("/profile_inspection/estimate",
        // estimate_qos, std::bind(&CutProfileServer::profileEstimateCallback,this,
        // std::placeholders::_1));

        auto marker_qos = rclcpp::QoS(1).reliable().transient_local();
        visualization_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/cut_profile/cut_plan",marker_qos);
        
        axis_trajectory_pub_=create_publisher<hb_robot_interfaces::msg::CutAxisTrajectory>(
            "/cut_profile/axis_trajectory",rclcpp::QoS(16).best_effort().transient_local());
        inspection_seeds_pub_ = create_publisher<hb_robot_interfaces::msg::CutInspectionSeeds>(
            "/cut_profile/inspection_seeds", marker_qos);
        
        collision_debug_pub_ =
    create_publisher<visualization_msgs::msg::MarkerArray>(
        "/cut_profile/debug_collision", marker_qos);

        debug_robot_pub_ = create_publisher<moveit_msgs::msg::DisplayRobotState>("/cut_profile/debug_robot",marker_qos);

    }

    void CutProfileServer::initialize(){

        move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(),planning_group_);
        move_group_->setPlanningTime(planning_time_);
        initializeRobotStationaryMonitor();
        

        if (!has_parameter("cut_planning.mode")) {
            declare_parameter<std::string>(
                "cut_planning.mode", "monolithic");
        }

        const auto mode =
            get_parameter("cut_planning.mode").as_string();

        if (mode == "monolithic") {
            cut_planning_mode_ = CutPlanningMode::Monolithic;
        } else if (mode == "independent") {
            cut_planning_mode_ = CutPlanningMode::Independent;
        } else {
            throw std::invalid_argument(
                "cut_planning.mode must be 'monolithic' or 'independent'");
        }

        RCLCPP_INFO(
            get_logger(),
            "Cut planning mode: %s",
            mode.c_str());




        planning_scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(shared_from_this(),"robot_description");
        if(!planning_scene_monitor_->getPlanningScene()){
            throw std::runtime_error("failed to create planning scene");
        }

        
        
        planning_scene_monitor_->startStateMonitor();
        if (const auto monitor = planning_scene_monitor_->getStateMonitor())
            monitor->enableCopyDynamics(true);
        planning_scene_monitor_->startSceneMonitor("/monitored_planning_scene");
        planning_scene_monitor_->startWorldGeometryMonitor();
        // const bool scene_recieved  = 
        bool synchronized = false;
        for(int attempt = 0; attempt <5; attempt++){
            synchronized = planning_scene_monitor_->requestPlanningSceneState("/get_planning_scene");
            if(synchronized) break;
            RCLCPP_WARN(get_logger(), " couldnt get PSM on attempt %zu",attempt);
            std::this_thread::sleep_for(std::chrono::seconds(2));
        }

        
        if(!synchronized){
             RCLCPP_INFO(
                get_logger(),
                "couldnt synchoroniz psm with move group");
            throw std::runtime_error("cuttin gplan sync failed");
            
        }
        RCLCPP_INFO(
                get_logger(),
                "synchoronized epsm with move group");
        const auto robot_model =
                move_group_->getRobotModel();
        validateInspectionHome(robot_model, planning_group_, inspection_home_state_);

        

        
        const auto count_parameter = [this](const std::string& name, int64_t fallback, bool allow_zero = false) {
            if (!has_parameter(name)) declare_parameter<int64_t>(name, fallback);
            const auto value = get_parameter(name).as_int();
            if (value < (allow_zero ? 0 : 1)) throw std::invalid_argument(name + " is out of range");
            return static_cast<std::size_t>(value);
        };
        const auto double_parameter = [this](const std::string& name, double fallback) {
            if (!has_parameter(name)) declare_parameter<double>(name, fallback);
            return get_parameter(name).as_double();
        };
        const auto bool_parameter = [this](const std::string& name, bool fallback) {
            if (!has_parameter(name)) declare_parameter<bool>(name, fallback);
            return get_parameter(name).as_bool();
        };
        motion::CutPlannerOptions geometry_options;
        if (!has_parameter("cut_geometry.direction_seed_states"))
            declare_parameter<std::vector<std::string>>("cut_geometry.direction_seed_states",
                {"cut_forward", "cut_down", "cut_up"});
        geometry_options.direction_seed_states =
            get_parameter("cut_geometry.direction_seed_states").as_string_array();
        geometry_options.direction_seed_pose_samples =
            count_parameter("cut_geometry.direction_seed_pose_samples", 12);
        geometry_options.max_pose_samples = count_parameter("cut_geometry.max_pose_samples", 48);
        geometry_options.feasible_samples = count_parameter("cut_geometry.feasible_samples", 4);
        geometry_options.refinement_iterations = count_parameter("cut_geometry.refinement_iterations", 8);
        geometry_options.ik_timeout_s = double_parameter("cut_geometry.ik_timeout_s", 0.05);
        geometry_options.waypoint_beam_width = count_parameter("cut_geometry.waypoint_beam_width", 3);
        geometry_options.explore_ik_branches = bool_parameter("cut_geometry.explore_ik_branches", true);
        geometry_options.ik_consistency_rad = double_parameter("cut_geometry.ik_consistency_rad", 2.0);
        geometry_options.repair_joint_step_rad = double_parameter("cut_geometry.repair_joint_step_rad", 0.03);
        geometry_options.repair_roll_step_rad = double_parameter("cut_geometry.repair_roll_step_rad", 0.15);
        cut_planner_ = std::make_unique<motion::CutPlanner>(robot_model, planning_group_, plasma_link_, geometry_options);
        motion::CutGraphPlanner::Options graph_options;
        graph_options.return_home_between_cuts = bool_parameter("cut_transit.return_home_between_cuts", true);
        graph_options.return_home_after_last_cut = bool_parameter("cut_transit.return_home_after_last_cut", true);
        graph_options.tcp_link = plasma_link_;
        graph_options.max_candidates_per_segment = count_parameter("cut_sampling.max_candidates", 32);
        graph_options.transit_weight = double_parameter("cut_cost.transit_weight", 1.0);
        graph_options.process_weight = double_parameter("cut_cost.process_weight", 1.0);
        graph_options.preferred_joint_travel_rad = double_parameter("cut_cost.preferred_joint_travel_rad", 1.57);
        graph_options.excess_travel_weight = double_parameter("cut_cost.excess_travel_weight", 2.0);
        graph_options.max_transit_joint_travel_rad = double_parameter("cut_cost.max_transit_joint_travel_rad", 0.0);

        motion::ProcessGeneratorOptions options;
        options.max_candidates_per_roll = count_parameter("cut_sampling.max_candidates_per_roll", 2, true);
        options.rank_transits_via_home = graph_options.return_home_between_cuts;
        options.roll_samples = count_parameter("cut_sampling.roll_samples", 12);
        options.seeds_per_roll = count_parameter("cut_sampling.seeds_per_roll", 16);
        options.global_seeds_per_roll = count_parameter("cut_sampling.global_seeds_per_roll", 2, true);
        options.local_seed_radius_rad = double_parameter("cut_sampling.local_seed_radius_rad", 0.35);
        options.local_ik_consistency_rad = double_parameter("cut_sampling.local_ik_consistency_rad", 0.75);
        options.retention_transit_weight = graph_options.transit_weight;
        options.retention_process_weight = graph_options.process_weight;
        options.preferred_joint_travel_rad = graph_options.preferred_joint_travel_rad;
        options.excess_travel_weight = graph_options.excess_travel_weight;
        options.max_translation_step_m = 0.003;
        options.max_joint_step_rad = 0.20;
        options.max_candidates = graph_options.max_candidates_per_segment;

        process_generator_ = std::make_unique<motion::CutProcessTrajectoryGenerator>
        (   move_group_->getRobotModel(),
            planning_group_,
            plasma_link_,
            options);

        

        cut_graph_planner_ = std::make_unique<motion::CutGraphPlanner>(
            move_group_->getRobotModel(),
            planning_group_,
            [this](const moveit::core::RobotState& from, 
            const moveit::core::RobotState& to
        ){
            return planToState(from,to);
        },

        [this](const motion::CutSegment& segment, 
            const motion::ProcessCandidate& candidate
        )->std::optional<motion::SegmentMotionPlan>{
            
            const auto parameters = motion::processParamsForFeature(
                cut_process_params_, segment.type, web_cut_speed_m_s_);

            if(candidate.approach.empty() ||
            candidate.cut.empty()||
            candidate.retract.empty()){
                return std::nullopt;
            }
            
            move_group_->clearPoseTargets();
            move_group_->clearPathConstraints();
            move_group_->setMaxVelocityScalingFactor(0.2);
            move_group_->setMaxAccelerationScalingFactor(0.2);
            move_group_->setPlanningPipelineId("pilz_industrial_motion_planner");
            move_group_->setPlannerId("LIN");

            motion::SegmentMotionPlan result;

            auto approach_ = makeLinPlan(*candidate.approach.front(),
            *candidate.approach.back(),parameters.approach_vel_m_s);
            if(!approach_){
                RCLCPP_ERROR(get_logger(),"failed on approach linear");
                return std::nullopt;
            }
            result.approach = *approach_;
            auto cut_ = makeLinPlan(getFinalState(result.approach),*candidate.cut.back(),parameters.cut_speed_m_s);
            if(!cut_){
                RCLCPP_ERROR(get_logger(),"failed on start linear");
                return std::nullopt;
            }            
            result.cut = *cut_;
            auto retract_ = makeLinPlan(getFinalState(result.cut),*candidate.retract.back(),parameters.retract_vel_m_s);
            if(!retract_){
                RCLCPP_ERROR(get_logger(),"failed on retract linear");
                return std::nullopt;
            }
            result.retract = *retract_;           
            return result;
        },
        graph_options
            );
        

        cut_planner_->setDebugVisCallback([this](const motion::CutSegment segment){
            publishCandidateVisualization(segment);
        }
        );

        cut_planner_->setCollisionDebugVisCallback([this](const motion::CollisionDebugEvent& event){
            publishCollisionDebug(event);
        });
        const auto trajectory_qos = rclcpp::QoS(1).transient_local().reliable();
        batch_traj_pub_ = create_publisher<moveit_msgs::msg::DisplayTrajectory>(
            "/cut_profile/batch_preview",trajectory_qos);

        display_traj_pub_ = create_publisher<moveit_msgs::msg::DisplayTrajectory>("/display_planned_path",
        trajectory_qos
        //rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local()
    );

        RCLCPP_INFO(
                get_logger(),
                "Plasma link parameter: '%s'",
                plasma_link_.c_str());
        RCLCPP_INFO(get_logger(),"moveit initialized cam TCP manipulator group");
        RCLCPP_INFO(get_logger(),"Planning Frame: %s",move_group_->getPlanningFrame().c_str());
        RCLCPP_INFO(get_logger(), "Pose reference frame: %s", move_group_->getPoseReferenceFrame().c_str());
        RCLCPP_INFO(get_logger(),"End-effector link %s",move_group_->getEndEffectorLink().c_str());
        RCLCPP_INFO(get_logger(),"Skipping Motion %s",skip_motion_?"yes":"no");
        
        initializeRelocalization();
        RCLCPP_INFO(get_logger(),"CutProfileServer Initialized"); 


    }




    rclcpp_action::GoalResponse CutProfileServer::handleGoal(const rclcpp_action::GoalUUID & , 
    std::shared_ptr<const CutProfile::Goal> goal){

        RCLCPP_INFO(
            get_logger(),
            "CutProfile handleGoal entered: "
            "execute=%d plan_id=%s cut_id=%s",
            goal->execute,
            goal->plan_id.c_str(),
            goal->cut_id.c_str());

        

        const bool escape_busy = escape_busy_.load();
        const bool cut_id_empty = goal->cut_id.empty();

        const bool standoff_finite =
            std::isfinite(goal->standoff);
        const bool standoff_valid =
            standoff_finite && goal->standoff >= 0.0;

        const bool pos_tol_finite =
            std::isfinite(goal->pos_tol);
        const bool pos_tol_valid =
            pos_tol_finite && goal->pos_tol > 0.0;

        const bool ang_tol_finite =
            std::isfinite(goal->ang_tol);
        const bool ang_tol_valid =
            ang_tol_finite && goal->ang_tol > 0.0;

        const bool has_intervals =
            !goal->intervals.empty();

        const bool parent_missing =
            has_intervals && goal->parent_plan_id.empty();

        RCLCPP_INFO(
        get_logger(),
        "[CUT GOAL] RECEIVED "
        "execute=%d plan_id='%s' cut_id='%s' "
        "parent_plan_id='%s' "
        "busy=%d escape_busy=%d "
        "standoff=%.9f finite=%d valid=%d "
        "pos_tol=%.9f finite=%d valid=%d "
        "ang_tol=%.9f finite=%d valid=%d "
        "intervals=%zu parent_missing=%d "
        "skip_motion=%d process_enabled=%d "
        "approval_required=%d",
        static_cast<int>(goal->execute),
        goal->plan_id.c_str(),
        goal->cut_id.c_str(),
        goal->parent_plan_id.c_str(),
        static_cast<int>(busy_.load()),
        static_cast<int>(escape_busy),
        goal->standoff,
        static_cast<int>(standoff_finite),
        static_cast<int>(standoff_valid),
        goal->pos_tol,
        static_cast<int>(pos_tol_finite),
        static_cast<int>(pos_tol_valid),
        goal->ang_tol,
        static_cast<int>(ang_tol_finite),
        static_cast<int>(ang_tol_valid),
        goal->intervals.size(),
        static_cast<int>(parent_missing),
        static_cast<int>(skip_motion_),
        static_cast<int>(process_enabled_),
        static_cast<int>(require_plan_approval_));

            // --------------------------------------------------
            // Gate 1: basic goal validation
            // --------------------------------------------------

            if (escape_busy ||
                cut_id_empty ||
                !standoff_valid ||
                !pos_tol_valid ||
                !ang_tol_valid)
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "[CUT GOAL] REJECTED: basic validation "
                    "escape_busy=%d "
                    "cut_id_empty=%d "
                    "standoff_invalid=%d "
                    "pos_tol_invalid=%d "
                    "ang_tol_invalid=%d",
                    static_cast<int>(escape_busy),
                    static_cast<int>(cut_id_empty),
                    static_cast<int>(!standoff_valid),
                    static_cast<int>(!pos_tol_valid),
                    static_cast<int>(!ang_tol_valid));

                return rclcpp_action::GoalResponse::REJECT;
            }

            RCLCPP_INFO(
                get_logger(),
                "[CUT GOAL] PASS: basic validation");

                if (cut_planning_mode_ == CutPlanningMode::Independent &&
                goal->execute &&
                goal->plan_id.empty()) {

                RCLCPP_ERROR(
                    get_logger(),
                    "[CUT GOAL] REJECT: Independent mode requires a stored plan_id "
                    "for execution; batch planning cannot execute directly");

                return rclcpp_action::GoalResponse::REJECT;
        }

            // --------------------------------------------------
            // Gate 2: interval validation
            // --------------------------------------------------

            for (std::size_t i = 0;
                i < goal->intervals.size(); ++i)
            {
                const auto& interval = goal->intervals[i];

                if (!hb_robot::recovery::validInterval(interval))
                {
                    RCLCPP_ERROR(
                        get_logger(),
                        "[CUT GOAL] REJECTED: "
                        "invalid interval index=%zu "
                        "total_intervals=%zu "
                        "execute=%d plan_id='%s'",
                        i,
                        goal->intervals.size(),
                        static_cast<int>(goal->execute),
                        goal->plan_id.c_str());

                    return rclcpp_action::GoalResponse::REJECT;
                }
            }

            RCLCPP_INFO(
                get_logger(),
                "[CUT GOAL] PASS: all %zu intervals valid",
                goal->intervals.size());

            // --------------------------------------------------
            // Gate 3: recut parent validation
            // --------------------------------------------------

            if (parent_missing)
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "[CUT GOAL] REJECTED: "
                    "recut intervals provided but "
                    "parent_plan_id is empty; "
                    "intervals=%zu cut_id='%s'",
                    goal->intervals.size(),
                    goal->cut_id.c_str());

                return rclcpp_action::GoalResponse::REJECT;
            }

            RCLCPP_INFO(
                get_logger(),
                "[CUT GOAL] PASS: parent-plan validation");

            // --------------------------------------------------
            // Gate 4: atomic execution ownership
            // --------------------------------------------------

            bool idle = false;

            if (!busy_.compare_exchange_strong(idle, true))
            {
                RCLCPP_WARN(
                    get_logger(),
                    "[CUT GOAL] REJECTED: SERVER BUSY "
                    "execute=%d plan_id='%s' cut_id='%s'",
                    static_cast<int>(goal->execute),
                    goal->plan_id.c_str(),
                    goal->cut_id.c_str());
                    

                return rclcpp_action::GoalResponse::REJECT;
            }


            RCLCPP_INFO(
                get_logger(),
                "[CUT GOAL] ACCEPTED "
                "execute=%d plan_id='%s' cut_id='%s'",
                static_cast<int>(goal->execute),
                goal->plan_id.c_str(),
                goal->cut_id.c_str());
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;


        }

        
        
       

    void CutProfileServer::requestCutStop(){

        latchMotionStop("requestCutStop");
        
        // Stop requests precede any feedback wait and never wait for a BT tick.
         if (torch_controller_)
    {
        // An idle stop or canceled planner is not a torch process fault.
        // Physical cut/height interruption retains the existing fault latch.
        if (process_enabled_ &&
            (motion_active_.load() || recovery_motion_active_.load() ||
             retreat_active_.load() || height_phase_.load() != HeightPhase::IDLE))
            torch_controller_->emergencyShutdown(
                "Cut stop requested");
        else
            torch_controller_->requestOutputOff();
    }
        if(move_group_) move_group_->stop();
        approval_cv_.notify_all();
    }

    rclcpp_action::CancelResponse CutProfileServer::handleCancel(
        const std::shared_ptr<GoalHandleCutProfile> goal_handle) {
        const auto goal = goal_handle->get_goal();
        const bool planning_only = !goal->execute && goal->plan_id.empty();
        RCLCPP_WARN(get_logger(),
            "[CUT CANCEL] planning_only=%d plan='%s'; %s",
            int(planning_only), goal->plan_id.c_str(),
            planning_only ? "waiting for planning checkpoint" : "requesting physical stop");
        // MoveGroup::stop() stops trajectory execution; it does not reliably
        // interrupt a blocking planning request. The worker checks cancellation.
        if (!planning_only) requestCutStop();
        approval_cv_.notify_all();
        return rclcpp_action::CancelResponse::ACCEPT;
    }

   void CutProfileServer::releaseGoalAdmission()
        {
            busy_.store(false, std::memory_order_release);

            RCLCPP_INFO(
                get_logger(),
                "[CUT HANDOFF] Admission released");
        }
    void CutProfileServer::handleAccepted(const std::shared_ptr<GoalHandleCutProfile> goal_handle){
      
    std::lock_guard<std::mutex> worker_lock(worker_mutex_);

    // A previously completed action may still have a
    // joinable worker thread. Join it before replacing worker_.
    if (worker_.joinable())
        worker_.join();

    worker_ = std::thread([this, goal_handle]()
    {
        try
        {
            execute(goal_handle);
        }
        catch (const PlanningCanceled& e)
        {
            RCLCPP_WARN(get_logger(), "[CUT PLAN CANCELED] %s", e.what());
            auto result = std::make_shared<CutProfile::Result>();
            result->message = e.what();
            result->cut_id = goal_handle->get_goal()->cut_id;
            result->success = false;
            result->executed = false;
            result->interrupted = false;
            releaseGoalAdmission();
            if (goal_handle->is_canceling()) goal_handle->canceled(result);
            else goal_handle->abort(result); // A containment request canceled planning.
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(
                get_logger(),
                "[CUT WORKER] Exception: %s",
                e.what());

            const bool interrupted_motion = motion_active_.load();
            if (goal_handle->get_goal()->execute || interrupted_motion)
                requestCutStop();
            if (interrupted_motion) stopHeightAsync();
            // A cut interruption is not evidence that the workpiece moved.
            // TaskState's IMU supervision owns transform invalidation.

            auto result =
                std::make_shared<CutProfile::Result>();

            result->message = e.what();
            result->plan_id =
                goal_handle->get_goal()->plan_id;
            result->cut_id =
                goal_handle->get_goal()->cut_id;

            result->success = false;
            result->interrupted = motion_active_;
            const auto pending=stored_plans_.find(result->plan_id);
            if(pending!=stored_plans_.end() && pending->second.localization_started) {
                result->interrupted=true;
                result->executed=pending->second.consumed;
                result->execution_version=execution_version_;
                result->completed_segments=completed_segments_;
                result->active_segment=active_segment_;
            }

            motion_active_ = false;

            // Release admission BEFORE the client receives
            // the terminal result.
            releaseGoalAdmission();

            if (goal_handle->is_canceling())
                goal_handle->canceled(result);
            else
                goal_handle->abort(result);
        }

        // IMPORTANT:
        // No busy_=false here.
        // Every normal terminal path releases admission
        // before publishing its result.
    });
}






    std::optional<WorkpieceReference>
            CutProfileServer::latestWorkpieceReference() const
            {
                std::lock_guard<std::mutex> lock(
                    reference_mutex_);

                return latest_reference_;
            }

    void CutProfileServer::profileEstimateCallback(
        const hb_robot_interfaces::msg::ProfileEstimate::SharedPtr msg
    ){
        std::lock_guard<std::mutex>lock(estimate_mutex_);
        latest_estimate_ = *msg;
    }

    std::optional<hb_robot_interfaces::msg::ProfileEstimate> CutProfileServer::latestProfileEstimate()const{
        std::lock_guard<std::mutex> lock(estimate_mutex_);
        return latest_estimate_;
    }

    bool CutProfileServer::prepareCuttingScene(
            const planning_scene::PlanningScenePtr& scene)
        {
            if (!scene)
                return false;

            scene->getWorldNonConst()->removeObject(
                "inspection_workpiece");

            const auto world = scene->getWorld();

            return world &&
                !world->hasObject("inspection_workpiece") &&
                world->hasObject("wk_workpiece_collision");
        }

    void CutProfileServer::publishFeedback(const std::shared_ptr<GoalHandleCutProfile>& goal_handle,
            const std::string& stage){
                auto feedback = std::make_shared<CutProfile::Feedback>();
                feedback->stage = stage;
                goal_handle->publish_feedback(feedback);
            }








    std::optional<moveit::planning_interface::MoveGroupInterface::Plan> CutProfileServer::makeLinPlan(
        const moveit::core::RobotState& start_state,
        const   moveit::core::RobotState& goal_state,
        double tcp_velocity_m_s
    ){
            checkPlanningCancellation();
            constexpr double max_pilz_tcp_vel_m_s =  1.0;
  
            double vel_scale = tcp_velocity_m_s / max_pilz_tcp_vel_m_s;
            if(!std::isfinite(vel_scale)|| vel_scale <=0.0 || vel_scale > 1.0){
                return std::nullopt;
            }
                move_group_->setStartState(start_state);
                move_group_->setPlanningPipelineId("pilz_industrial_motion_planner");
                move_group_->setPlannerId("LIN");
                move_group_->setMaxVelocityScalingFactor(vel_scale);
                move_group_->setMaxAccelerationScalingFactor(0.1);
                move_group_->setJointValueTarget(goal_state);
                // const Eigen::Isometry3d goal_tf = goal_state.getGlobalLinkTransform(plasma_link_);
                // geometry_msgs::msg::Pose goal_pose = tf2::toMsg(goal_tf);
                // move_group_->setPoseTarget(goal_pose, plasma_link_);
                moveit::planning_interface::MoveGroupInterface::Plan plan;
                const auto result = move_group_->plan(plan);
                checkPlanningCancellation();
                if(result!= moveit::core::MoveItErrorCode::SUCCESS){
                    return std::nullopt;
                }  
                return plan;
            };

    
        // std::optional<motion::SegmentMotionPlan> CutProfileServer::planSegmentPilzLinear(
        //     const motion::CutSegment& segment, const moveit::core::RobotState& actual_approach
        // ){
        //     motion::SegmentMotionPlan segment_motion_plan;
        //     move_group_->clearPoseTargets();
        //     move_group_->clearPathConstraints();
        //     move_group_->setMaxVelocityScalingFactor(0.2);
        //     move_group_->setMaxAccelerationScalingFactor(0.2);
        //     move_group_->setPlanningPipelineId("pilz_industrial_motion_planner");
        //     move_group_->setPlannerId("LIN");
        //     // try the approach linear
        //     auto approach_ = makeLinPlan(actual_approach,*segment.start_state, cut_process_params_.approach_vel_m_s)
        //     if(!approach_){
        //         RCLCPP_ERROR(get_logger(),"failed on approach linear");
        //         return std::nullopt;
        //     }
        //     segment_motion_plan.approach = approach_.value();
        //     auto start_ = makeLinPlan(getFinalState(segment_motion_plan.approach),*segment.end_state,cut_process_params_.approach_vel_m_s);
        //     if(!start_){
        //         RCLCPP_ERROR(get_logger(),"failed on start linear");
        //         return std::nullopt;
        //     }            
        //     segment_motion_plan.cut = start_.value();
        //     auto retract_ = makeLinPlan(getFinalState(segment_motion_plan.cut),*segment.retract_state,cut_process_params_.cut_speed_m_s);
        //     if(!retract_){
        //         RCLCPP_ERROR(get_logger(),"failed on retract linear");
        //         return std::nullopt;
        //     }
        //     segment_motion_plan.retract = retract_.value();           
        //     return segment_motion_plan;
        // }


    std::optional<moveit::planning_interface::MoveGroupInterface::Plan> CutProfileServer::planConstrainedCut(
                const motion::CutSegment& segment,
                double pos_tol,
                double ang_tol
            ){

                
                const auto path_constraints = cut_planner_->makeBoxConstraints(segment,pos_tol,ang_tol);
                move_group_->clearPoseTargets();
                move_group_->clearPathConstraints();
                move_group_->setPlanningPipelineId("ompl");
                move_group_->setStartState(*segment.start_state);
                move_group_->setPathConstraints(path_constraints);
                Eigen::Isometry3d end_pose = segment.start_pose;
                end_pose.translate(Eigen::Vector3d(0.005,0.0,0.0));


                move_group_->setPoseTarget(tf2::toMsg(end_pose),plasma_link_);
                move_group_->setPlanningTime(planning_time_);
                moveit::planning_interface::MoveGroupInterface::Plan plan;


                kinematic_constraints::KinematicConstraintSet constraint_set(move_group_->getRobotModel());
                constraint_set.add(path_constraints, move_group_->getRobotModel()->getModelFrame());
                auto check_state = [&](const std::string& name, const moveit::core::RobotState& state){
                    const auto result = constraint_set.decide(state,true);


                    const Eigen::Isometry3d tcp = state.getGlobalLinkTransform(plasma_link_);
                     const Eigen::Vector3d local =
                            segment.start_pose.linear().transpose() *
                            (tcp.translation() -
                            0.5 * (segment.start_pose.translation() +
                                    segment.end_pose.translation()));
                      RCLCPP_INFO(
                                get_logger(),
                                "%s: constraint=%s | "
                                "box local [mm] = %.3f %.3f %.3f",
                                name.c_str(),
                                result.satisfied ? "YES" : "NO",
                                1000.0 * local.x(),
                                1000.0 * local.y(),
                                1000.0 * local.z());
                };
                check_state("START", *segment.start_state);
                check_state("END",   *segment.end_state);

                

                moveit::core::RobotState test_goal =
                    *segment.start_state;

                const auto* jmg =
                    test_goal.getJointModelGroup(planning_group_);

                const bool ik_ok =
                    test_goal.setFromIK(
                        jmg,
                        end_pose,
                        plasma_link_,
                        1.0);

                test_goal.update();

                RCLCPP_INFO(
                    get_logger(),
                    "5 mm goal exact IK: %s",
                    ik_ok ? "YES" : "NO");

                if (ik_ok)
                {
                    check_state("5MM IK GOAL", test_goal);
                }


                const auto result = move_group_->plan(plan);
                move_group_->clearPoseTargets();
                move_group_->clearPathConstraints();
                if(result != moveit::core::MoveItErrorCode::SUCCESS){
                    RCLCPP_ERROR(get_logger(),"constrained planner failed");
                    return std::nullopt;

                }

                RCLCPP_ERROR(get_logger(),"constrained planner worked");

                return plan;

                

            }

    
    std::optional<moveit::planning_interface::MoveGroupInterface::Plan>
    CutProfileServer::planToState(
        const moveit::core::RobotState& start_state,
        const moveit::core::RobotState& target_state)
    {
        checkPlanningCancellation();
        auto options=cutTransitSearchParameters(*this);
        options.velocity_scaling = transit_velocity_scaling_;
        options.acceleration_scaling = transit_acceleration_scaling_;
        // Enable the new guided PTP planner.
        options.guided_ptp_enabled = true;
        options.guided_check_step_rad = .01; // Match dispatch/recovery validation.
        options.guide_link = plasma_link_;

        // Use the actual SRDF named home configuration.
        const auto* jmg =
            move_group_->getRobotModel()->getJointModelGroup(
                planning_group_);

        if (!jmg)
            return std::nullopt;

        
        options.guided_joint_limits_rad = {
            1.25,  // shoulder_pan_joint
            1.25,  // shoulder_lift_joint
            1.25,  // elbow_joint
            1.25,  // wrist_1_joint
            1.25,  // wrist_2_joint
            1.25   // wrist_3_joint
        };
        moveit::core::RobotState home(
            move_group_->getRobotModel());

        home.setToDefaultValues();

        // Replace "home" if your SRDF uses another name.
        const auto& state_names = jmg->getDefaultStateNames();

            if (std::find(
                    state_names.begin(),
                    state_names.end(),
                    inspection_home_state_) == state_names.end())
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "[GUIDED PTP] No named home state: %s", inspection_home_state_.c_str());

                return std::nullopt;
            }
        home.setToDefaultValues(jmg, inspection_home_state_);

        home.copyJointGroupPositions(
            jmg, options.home_joints);

        // On a staging-to-cut leg, guide relative to that named posture.
        // The graph separately plans inspection_home <-> staging, so this
        // never substitutes a fictional robot start configuration.
        const auto direction_names=get_parameter("cut_geometry.direction_seed_states").as_string_array();
        for (const auto& name : direction_names) {
            const auto posture=motion::namedCutPosture(start_state,jmg,name);
            if (!posture) continue;
            const auto matches=[&](const auto& state) {
                for(const auto& variable:jmg->getVariableNames())
                    if(std::abs(state.getVariablePosition(variable)-posture->getVariablePosition(variable))>1e-6)
                        return false;
                return true;
            };
            if(matches(start_state) || matches(target_state)) {
                posture->copyJointGroupPositions(jmg,options.home_joints);
                RCLCPP_INFO(get_logger(),"[CUT SEED TRANSIT] guided reference=%s",name.c_str());
                break;
            }
        }

        // Use a consistent snapshot of the planning scene.
        {
            planning_scene_monitor::LockedPlanningSceneRO locked(
                planning_scene_monitor_);

            if (!locked)
                return std::nullopt;

            planning_scene::PlanningScenePtr snapshot =
                locked->diff();

            snapshot->decoupleParent();
            if (!prepareCuttingScene(snapshot)) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Transit cutting scene normalization failed");
                return std::nullopt;
            }

            options.scene = snapshot;
        }

        if(!transit_scene_planner_) transit_scene_planner_=std::make_unique<PrivateScenePlanner>(shared_from_this());
        options.request_plan_in_scene=[this](auto& group,auto& plan,const auto& scene) {
            declarePlanningPipeline(*this,group.getPlanningPipelineId());
            return transit_scene_planner_->plan(group,plan,scene);
        };

        // Search budgets and spatial offsets come from transit.* parameters.
        // Preserve the original orientation and seed-relative joint bounds.
        options.guided_orientation_tolerance_rad = 0.35;
        options.guided_joint_consistency_rad = 1.0;
        auto planned = motion::planTransit(
            *move_group_,
            get_logger(),
            start_state,
            target_state,
            options);
        checkPlanningCancellation();
        return planned;
        // return motion::planTransit(*move_group_, get_logger(), start_state, target_state);
    }


    // std::optional<moveit::planning_interface::MoveGroupInterface::Plan> CutProfileServer::planToState(
    //         const moveit::core::RobotState& start_state,
    //         const moveit::core::RobotState& target_state
    // ){

    //     using Plan = moveit::planning_interface::MoveGroupInterface::Plan;

    //     struct Metrics {
    //     double total = 0.0;
    //     double max_joint = 0.0;
    //     double max_step = 0.0;
    //     double cost = std::numeric_limits<double>::infinity();
    // };



    //     move_group_->clearPoseTargets();
    //     move_group_->clearPathConstraints();
    //     move_group_->setPlanningTime(planning_time_);
    //     move_group_->setMaxVelocityScalingFactor(0.1);
    //     move_group_->setMaxAccelerationScalingFactor(0.1);
    //     move_group_->setStartState(start_state);
    //     move_group_->setJointValueTarget(target_state);


    //     move_group_->setPlanningPipelineId("pilz_industrial_motion_planner");
    //     move_group_->setPlannerId("PTP");

    //     Plan ptp_plan;
    //     if(move_group_->plan(ptp_plan)==moveit::core::MoveItErrorCode::SUCCESS){
    //         RCLCPP_INFO(get_logger(),"ptp worked with pilz");
    //         return ptp_plan;
    //     }
    //     RCLCPP_INFO(get_logger(),"pilz ptp failed, try omply");

    //     move_group_->clearPoseTargets();
    //     move_group_->clearPathConstraints();
    //     move_group_->setPlanningTime(planning_time_);
    //     move_group_->setMaxVelocityScalingFactor(0.1);
    //     move_group_->setMaxAccelerationScalingFactor(0.1);
    //     move_group_->setStartState(start_state);
    //     move_group_->setJointValueTarget(target_state);

    //     move_group_->setPlanningPipelineId("ompl");
    //     move_group_->setPlannerId("RRTConnectkConfigDefault");
    //     // move_group_->setPlannerId("RRTstarkConfigDefault");
    //     move_group_->setPlanningTime(5.0);

        
    //     moveit::planning_interface::MoveGroupInterface::Plan plan;
    //     if(!static_cast<bool>(move_group_->plan(plan))){
    //         RCLCPP_ERROR(get_logger(), "failed to plan joint motion");
    //         return std::nullopt;
    //     }
        
    //     return plan;
    // }

    moveit::core::RobotState CutProfileServer::getFinalState(const moveit::planning_interface::MoveGroupInterface::Plan& plan){
        moveit::core::RobotState ref_state (move_group_->getRobotModel());
        moveit::core::robotStateMsgToRobotState(plan.start_state_,ref_state);
        robot_trajectory::RobotTrajectory trajectory(move_group_->getRobotModel(),planning_group_);
        trajectory.setRobotTrajectoryMsg(ref_state,plan.trajectory_);
        return trajectory.getLastWayPoint();

    }

    std::shared_ptr<robot_trajectory::RobotTrajectory> CutProfileServer::planToTrajectory(
        const moveit::planning_interface::MoveGroupInterface::Plan& plan
    ){
        
        const auto robot_model = move_group_->getRobotModel();
        auto combined_ = std::make_shared<robot_trajectory::RobotTrajectory>(
            robot_model, planning_group_);
        moveit::core::RobotState start_state(robot_model);
        moveit::core::robotStateMsgToRobotState(plan.start_state_,start_state);
        robot_trajectory::RobotTrajectory traj(robot_model,planning_group_);
        traj.setRobotTrajectoryMsg(start_state,plan.trajectory_);
        combined_->append(traj,0.0);
        return combined_;
    }


    std::shared_ptr<robot_trajectory::RobotTrajectory> CutProfileServer::collateSegmentTrajectory(
        const motion::SegmentMotionPlan& smp
    ){
        const auto robot_model = move_group_->getRobotModel();
        auto combined_ = std::make_shared<robot_trajectory::RobotTrajectory>(
            robot_model, planning_group_);
        moveit::core::RobotState approach_start(robot_model);
        moveit::core::robotStateMsgToRobotState(smp.approach.start_state_,approach_start);
        robot_trajectory::RobotTrajectory ap_traj(robot_model,planning_group_);
        ap_traj.setRobotTrajectoryMsg(approach_start,smp.approach.trajectory_);
        combined_->append(ap_traj,0.0);
        /// cut
        moveit::core::RobotState cut_start(robot_model);
        moveit::core::robotStateMsgToRobotState(smp.cut.start_state_,cut_start);
        robot_trajectory::RobotTrajectory cut_traj(robot_model,planning_group_);
        cut_traj.setRobotTrajectoryMsg(cut_start,smp.cut.trajectory_);
        combined_->append(cut_traj,0.0);
        /// retract
        moveit::core::RobotState retract_start(robot_model);
        moveit::core::robotStateMsgToRobotState(smp.retract.start_state_,retract_start);
        robot_trajectory::RobotTrajectory ret_traj(robot_model,planning_group_);
        ret_traj.setRobotTrajectoryMsg(retract_start,smp.retract.trajectory_);
        combined_->append(ret_traj,0.0);
        
        return combined_;
    }


    CutProfileServer::MotionOutcome
CutProfileServer::waitForPlanApproval(
    const std::shared_ptr<GoalHandleCutProfile> goal_handle,
    const std::string& description)
{
    using namespace std::chrono_literals;
    if (!require_plan_approval_)
        return MotionOutcome::SUCCESS;

    RCLCPP_INFO(
        get_logger(),
        "[CUT APPROVAL] Awaiting approval: %s", description.c_str());

    publishFeedback(
        goal_handle, "awaiting plan approval: " + description);

   {
        std::lock_guard<std::mutex> lock(approval_mutex_);

        motion_approved_ = false;
        motion_rejected_ = false;

        approval_operation_ = description;

        approval_pending_ = true;
    }
    auto closeApprovalWindow = [&]()
    {
        std::lock_guard<std::mutex> lock(approval_mutex_);

        approval_pending_ = false;
        approval_operation_.clear();
    };

    while (rclcpp::ok())
    {
        // Explicit cancellation and stop requests remain terminal.
        if (goal_handle->is_canceling())
        {
            closeApprovalWindow();
            return MotionOutcome::CANCELED;
        }

        if (cut_stop_requested_.load() ||
            escape_busy_.load())
        {
            closeApprovalWindow();
            return MotionOutcome::FAILED;
        }

        bool approved = false;
        bool rejected = false;

        {
            std::lock_guard<std::mutex> lock(approval_mutex_);

            approved = motion_approved_;
            rejected = motion_rejected_;
        }

        if (rejected)
        {
            closeApprovalWindow();
            return MotionOutcome::REJECTED;
        }

        // Do not allow a temporarily stale TaskState to
        // terminate the approval window.
        const auto task = taskStateFreshness();

        if (!task.fresh)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                2000,
                "[CUT APPROVAL] Waiting for fresh TaskState "
                "age_ms=%.1f",
                task.age_ms);

            publishFeedback(
                goal_handle,
                "waiting for fresh TaskState; " + description);
        }
        else
        {
            // A fresh TaskState must still authorize execution.
            // This does not replace the final execution preflight.
            // const bool permitted =
            //     taskPermitsExecution();
            const bool permitted =
    hb_robot::recovery::geometryPermitted(task.state);

            if (!permitted)
            {   
                RCLCPP_WARN_THROTTLE(
                    get_logger(),
                    *get_clock(),
                    2000,
                    "[CUT APPROVAL] Authorization unavailable: "
                    "age_ms=%.1f supervision=%d imu=%d "
                    "scene=%d pose=%d motion_fault=%d "
                    "process_fault=%d status='%s'",
                    task.age_ms,
                    int(task.state.supervision_valid),
                    int(task.state.imu_stable),
                    int(task.state.scene_valid),
                    int(task.state.workpiece_pose_valid),
                    int(task.state.motion_fault_active),
                    int(task.state.process_fault_active),
                    task.state.status_message.c_str());

                if (task.state.motion_fault_active ||
                    task.state.process_fault_active ||
                    !task.state.workpiece_pose_valid ||
                    !task.state.scene_valid)
                {
                closeApprovalWindow();

                RCLCPP_ERROR(
                    get_logger(),
                    "[CUT APPROVAL] Fresh TaskState "
                    "does not permit execution");

                return MotionOutcome::FAILED;
                }
            }

            else if (approved)
            {
                // Recheck authorization immediately before returning.
                TaskState final_state;

                if (!taskPermitsExecution(&final_state))
                    continue;
                // Final approval-stage authorization check.
                // executeStored() must still perform its own
                // live scene, start-state and collision checks.
                // const bool final_permitted =
                //     taskPermitsExecution();

                // if (!final_permitted)
                // {
                //     // Freshness could have changed between checks.
                //     // Do not execute, but don't discard approval
                //     // solely because the state became stale.
                //     continue;
                // }

                closeApprovalWindow();

                RCLCPP_INFO(
                    get_logger(),
                    "[CUT APPROVAL] Approved and authorized: %s", description.c_str());

                return MotionOutcome::SUCCESS;
            }
        }

        std::unique_lock<std::mutex> lock(approval_mutex_);

        // approval_cv_.wait_for(
        //     lock,
        //     100ms,
        //     [&]()
        //     {
        //         return motion_approved_ ||
        //                motion_rejected_ ||
        //                goal_handle->is_canceling() ||
        //                cut_stop_requested_.load() ||
        //                escape_busy_.load() ||
        //                !rclcpp::ok();
        //     });
        approval_cv_.wait_for(lock, 100ms);
    }

    closeApprovalWindow();
    return MotionOutcome::FAILED;
}






    CutProfileServer::MotionOutcome CutProfileServer::executeMotion(
        const moveit::planning_interface::MoveGroupInterface::Plan& plan,
        const std::shared_ptr<GoalHandleCutProfile> goal_handle,
        const std::string& description
    ){

        // Evaluate and log the same snapshot: a later healthy TaskState must not
        // conceal the predicate which prevented this particular dispatch.
        const auto rejected = [&](const char* stage) -> std::optional<MotionOutcome> {
            const bool cancel = goal_handle->is_canceling();
            const bool stopped = cut_stop_requested_.load();
            const auto task = taskStateFreshness();
            const auto& s = task.state;
            const bool permitted = task.fresh && hb_robot::recovery::geometryPermitted(s);
            if (!cancel && !stopped && permitted) return std::nullopt;
            const char* predicate = cancel ? "goal_canceling" : stopped ? "cut_stop_requested" :
                !task.received ? "task_missing" : !task.fresh ? "task_fresh" :
                s.motion_fault_active ? "motion_fault" : s.process_fault_active ? "process_fault" :
                !s.supervision_valid ? "supervision_valid" : !s.imu_stable ? "imu_stable" :
                !s.scene_valid ? "scene_valid" : !s.workpiece_pose_valid ? "pose_valid" : "geometry_permitted";
            RCLCPP_ERROR(get_logger(),
                "[CUT DISPATCH REJECTED] stage=%s description='%s' predicate=%s cancel=%d stop=%d "
                "generation=%llu task_received=%d task_fresh=%d task_age_ms=%.3f task_limit_ms=%d "
                "supervision=%d imu=%d scene_valid=%d pose_valid=%d motion_fault=%d process_fault=%d "
                "geometry=%llu pose=%llu scene=%llu",
                stage, description.c_str(), predicate, int(cancel), int(stopped),
                static_cast<unsigned long long>(stop_generation_.load()), int(task.received),
                int(task.fresh), task.age_ms, task_state_timeout_ms_, int(s.supervision_valid),
                int(s.imu_stable), int(s.scene_valid), int(s.workpiece_pose_valid),
                int(s.motion_fault_active), int(s.process_fault_active),
                static_cast<unsigned long long>(s.geometry_version),
                static_cast<unsigned long long>(s.pose_version),
                static_cast<unsigned long long>(s.scene_version));
            return cancel ? MotionOutcome::CANCELED : MotionOutcome::FAILED;
        };
        if (const auto failure = rejected("before_dispatch")) return *failure;
        RCLCPP_INFO(
        get_logger(),
        "Executing: %s",
        description.c_str()
    );

    publishFeedback(goal_handle, description);

    // A retained residual can have an already-reached approach/retract target.
    // Validate that hold with live feedback; never dispatch a zero-duration
    // trajectory to the controller or use a hold to hide a missing connection.
    const auto& joint_path=plan.trajectory_.joint_trajectory;
    if(joint_path.points.size()==1) {
        if(process_enabled_ && (!heightAtHomeAndReady() || !torch_controller_->hasFreshIO() ||
            torch_controller_->snapshot().output_on!=std::optional<bool>(false) ||
            torch_controller_->snapshot().transfer_detected!=std::optional<bool>(false)))
            return MotionOutcome::REJECTED;
        if(!waitForRobotStationary(std::chrono::milliseconds(3000),std::chrono::milliseconds(300)))
            return MotionOutcome::FAILED;
        const auto current=move_group_->getCurrentState(.5);
        const auto& target=joint_path.points.front().positions;
        if(!current || target.size()!=joint_path.joint_names.size() || target.empty())
            return MotionOutcome::REJECTED;
        for(size_t i=0;i<target.size();++i) {
            if(!std::isfinite(target[i]) || std::abs(current->getVariablePosition(joint_path.joint_names[i])-target[i])>.001) {
                RCLCPP_ERROR(get_logger(),"[CUT HOLD REJECT] description='%s' predicate=target_not_reached joint=%s tolerance_rad=0.001",
                    description.c_str(),joint_path.joint_names[i].c_str());
                return MotionOutcome::REJECTED;
            }
        }
        if(const auto failure=rejected("confirmed_hold")) return *failure;
        RCLCPP_INFO(get_logger(),"[CUT CHECKED HOLD] description='%s' stationary=1 target_reached=1 controller_goal=none",description.c_str());
        return MotionOutcome::SUCCESS;
    }

    const auto execution_result = move_group_->execute(plan);
    if (const auto failure = rejected("after_execution")) return *failure;
    if(!static_cast<bool>(execution_result)){
        
        RCLCPP_ERROR(
            get_logger(),
            "Motion execution failed: %s moveit_code=%d",
            description.c_str(), execution_result.val
        );
        return MotionOutcome::FAILED;
    }
    return MotionOutcome::SUCCESS;
    }
           
    ////////////////////////////////////////////////////////////////
    bool CutProfileServer::setFlapClosed(bool closed, const std::function<bool()>& canceled) {
        const char* command = closed ? "close" : "open";
        const auto result = hb_robot_skills::waitForFlapCommand(
            flap_client_, closed, flap_travel_time_,
            [&] { return !rclcpp::ok() || canceled(); },
            [&](const hb_robot_skills::FlapCommandResult& progress) {
                RCLCPP_INFO(get_logger(),
                    "[FLAP WAIT] command=%s stage=%s request=%lld elapsed_ms=%.1f "
                    "acknowledgement_ms=%.1f stationary=1 torch_ignition_blocked=1",
                    command, progress.stage.c_str(), static_cast<long long>(progress.request_id),
                    progress.elapsed_ms, progress.acknowledgement_ms);
            });
        const bool acknowledged = result.status == hb_robot_skills::FlapCommandStatus::ACKNOWLEDGED;
        const char* status = acknowledged ? "ACKNOWLEDGED" :
            result.status == hb_robot_skills::FlapCommandStatus::CANCELED ? "CANCELED" :
            result.status == hb_robot_skills::FlapCommandStatus::REJECTED ? "REJECTED" : "ERROR";
        RCLCPP_INFO(get_logger(),
            "[FLAP RESULT] command=%s result=%s stage=%s request=%lld elapsed_ms=%.1f "
            "acknowledgement_ms=%.1f travel_ms=%lld message='%s'",
            command, status, result.stage.c_str(), static_cast<long long>(result.request_id),
            result.elapsed_ms, result.acknowledgement_ms,
            static_cast<long long>(flap_travel_time_.count()), result.message.c_str());
        if (!acknowledged) RCLCPP_ERROR(get_logger(), "[FLAP] command=%s result=%s stage=%s: %s",
            command, status, result.stage.c_str(), result.message.c_str());
        return acknowledged;
    }

void CutProfileServer::initializeHeightInterface()
{
    auto integer = [this](const char* key, int fallback) {
        if (!has_parameter(key)) declare_parameter<int>(key, fallback);
        return static_cast<int>(get_parameter(key).as_int());
    };
    height_status_timeout_ms_ = integer("height.status_timeout_ms", 750);
    height_prepare_timeout_ms_ = integer("height.prepare_timeout_ms", 5000);
    height_search_timeout_ms_ = integer("height.search_timeout_ms", 8000);
    height_home_timeout_ms_ = integer("height.home_timeout_ms", 20000);
    height_pierce_dwell_ms_ = integer("height.pierce_dwell_ms", 0);
    if (!has_parameter("height.enable_voltage_tracking"))
        declare_parameter<bool>("height.enable_voltage_tracking", false);
    height_use_tracking_ = get_parameter("height.enable_voltage_tracking").as_bool();
    if (height_status_timeout_ms_ < 100 || height_prepare_timeout_ms_ <= 0 ||
        height_search_timeout_ms_ <= 0 || height_home_timeout_ms_ <= 0 ||
        height_pierce_dwell_ms_ < 0)
        throw std::invalid_argument("Invalid height timing parameters");

    height_service_receiver_ = std::make_unique<hb_robot_skills::IsolatedServiceExecutor>(
        *this, integer("height.reply_priority", 10));
    auto trigger = [this](const char* topic) {
        return height_service_receiver_->node().create_client<std_srvs::srv::Trigger>(
            get_node_topics_interface()->resolve_topic_name(topic), rmw_qos_profile_services_default);
    };
    height_prepare_client_ = trigger("/torch_height/prepare");
    height_search_client_ = trigger("/torch_height/arc_search");
    height_home_client_ = trigger("/torch_height/home");
    height_stop_client_ = trigger("/torch_height/stop");
    height_reset_client_ = trigger("/torch_height/reset_fault");
    // A waiting operator service must not block TaskState/timers on the default
    // callback group. All height command replies use their isolated executor.
    height_recovery_callbacks_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    height_reset_home_service_ = create_service<std_srvs::srv::Trigger>(
        "/cut_profile/reset_height_and_home",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
            resetHeightAndHome(*response);
        }, rmw_qos_profile_services_default, height_recovery_callbacks_);
    height_tracking_client_ = height_service_receiver_->node().create_client<std_srvs::srv::SetBool>(
        get_node_topics_interface()->resolve_topic_name("/torch_height/set_tracking_enabled"),
        rmw_qos_profile_services_default);
    height_status_receiver_ = std::make_unique<IsolatedCallbackNode>(
        *this, "_height_receiver");

height_full_status_sub_ =
    height_status_receiver_->node().create_subscription<std_msgs::msg::String>(
        get_node_topics_interface()->resolve_topic_name("/torch_height/status_full"),
        rclcpp::QoS(1),
        [this](std_msgs::msg::String::ConstSharedPtr msg) {
            const auto callback_entered = HeightClock::now();
            {
                std::lock_guard<std::mutex> lock(height_mutex_);
                if (height_last_callback_ != HeightClock::time_point{}) {
                    height_callback_gap_ms_ =
                        std::chrono::duration<double, std::milli>(
                            callback_entered - height_last_callback_).count();
                    height_max_callback_gap_ms_ = std::max(
                        height_max_callback_gap_ms_, height_callback_gap_ms_);
                }
                height_last_callback_ = callback_entered;
                ++height_callback_count_;
            }

            try {
                std::istringstream input(msg->data);
                std::vector<std::string> f;
                std::string part;

                while (std::getline(input, part, ','))
                    f.push_back(part);

                if (f.size() != 12)
                    throw std::invalid_argument("Height field count");

                auto number = [&f](
                    size_t i, int64_t low, int64_t high) -> int64_t {
                    size_t end = 0;
                    const auto value = std::stoll(f[i], &end);

                    if (end != f[i].size() ||
                        value < low || value > high) {
                        throw std::invalid_argument("Height field");
                    }

                    return value;
                };

                HeightStatus h;
                h.state = f[0];
                h.position = number(1, INT32_MIN, INT32_MAX);
                h.switch_active = number(2, 0, 1);
                h.fault = number(3, 0, 255);
                h.referenced = number(4, 0, 1);
                h.session = number(5, 0, UINT32_MAX);
                h.active_id = number(6, 0, UINT32_MAX);
                h.done_id = number(7, 0, UINT32_MAX);
                h.done_result = number(8, 0, 2);
                h.calibration = number(9, 0, 1);
                h.configured = number(10, 0, 1);
                h.tracking = number(11, 0, 1);
                h.received = callback_entered;

                double gap_ms = 0.0;
                double max_gap_ms = 0.0;
                uint64_t count = 0;

                {
                    std::lock_guard<std::mutex> lock(height_mutex_);

                    if (height_status_.received !=
                        HeightClock::time_point{}) {
                        gap_ms =
                            std::chrono::duration<double, std::milli>(
                                callback_entered -
                                height_status_.received).count();
                    }

                    if (gap_ms > height_status_max_gap_ms_)
                        height_status_max_gap_ms_ = gap_ms;

                    count = ++height_status_rx_count_;
                    max_gap_ms = height_status_max_gap_ms_;
                    height_status_ = h;
                }

                height_cv_.notify_all();

                // // Diagnostic threshold only; does not alter permission.
                // if (gap_ms > 750.0) {
                //     RCLCPP_WARN(
                //         get_logger(),
                //         "[HEIGHT RX GAP] count=%llu gap_ms=%.1f "
                //         "max_gap_ms=%.1f state=%s session=%u",
                //         static_cast<unsigned long long>(count),
                //         gap_ms,
                //         max_gap_ms,
                //         h.state.c_str(),
                //         h.session);
                // }

            } catch (const std::exception& e) {
                // Malformed status must not refresh the cached timestamp.
                {
                    std::lock_guard<std::mutex> lock(height_mutex_);
                    ++height_rejected_count_;
                }
                RCLCPP_WARN_THROTTLE(
                    get_logger(),
                    *get_clock(),
                    2000,
                    "[HEIGHT RX INVALID] %s",
                    e.what());
            }
        });
    height_status_receiver_->start();
    RCLCPP_INFO(get_logger(),
        "[HEIGHT RX CONFIG] topic=%s receiver=%s "
        "executor=isolated_context qos=reliable/volatile/keep_last_1 watchdog_ms=%d "
        "freshness=steady_callback_entry producer_timestamp=unavailable",
        height_full_status_sub_->get_topic_name(),
        height_status_receiver_->node().get_fully_qualified_name(),
        height_status_timeout_ms_);
}

CutProfileServer::HeightStatus CutProfileServer::heightSnapshot() const
{
    std::lock_guard<std::mutex> lock(height_mutex_);
    return height_status_;
}

bool CutProfileServer::heightValid(
    const HeightStatus& h, HeightClock::time_point at) const
{
    return heightCommunicationValid(h, at) && h.fault == 0 &&
        h.state != "FAULT" && h.state != "PAUSED";
}

bool CutProfileServer::heightAtHomeAndReady(bool log_status) const
{
    HeightStatus h;
    HeightClock::time_point checked_at;
    {
        std::lock_guard<std::mutex> lock(height_mutex_);
        h = height_status_;
        checked_at = HeightClock::now();
    }
    const bool ready = heightValid(h, checked_at) && h.state == "HOME" &&
        h.position == 0 && h.switch_active && h.referenced && !h.tracking;
    const double age_ms = h.received == HeightClock::time_point{}
        ? -1.0 : std::chrono::duration<double, std::milli>(
            checked_at - h.received).count();
    // Evaluate before logging: console delay must not age an old snapshot
    // while the dedicated receiver continues to accept newer status.
    if (log_status) RCLCPP_INFO(get_logger(),
        "[HEIGHT PREFLIGHT] state=%s position=%d switch=%d fault=%d "
        "referenced=%d session=%u configured=%d age_ms=%.1f limit_ms=%d ready=%d",
        h.state.c_str(), static_cast<int>(h.position), int(h.switch_active),
        h.fault, int(h.referenced), h.session, int(h.configured),
        age_ms, height_status_timeout_ms_, int(ready));
    return ready;
}

bool CutProfileServer::recoveryHardwareReady() const
{
    if (!torch_controller_ || !torch_controller_->hasFreshIO() ||
        torch_controller_->hasFault() || !heightAtHomeAndReady(false)) return false;
    const auto t = torch_controller_->snapshot();
    return t.output_on == std::optional<bool>(false) &&
           t.transfer_detected == std::optional<bool>(false);
}

bool CutProfileServer::requestHeightCommand(
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& client,
    const std::function<bool()>& canceled, uint32_t& command_id)
{
    command_id = 0;
    if (!rclcpp::ok() || (canceled && canceled()) ||
        !client || !client->wait_for_service(500ms)) return false;
    auto pending = client->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
    const auto deadline = HeightClock::now() + 3s;
    while (rclcpp::ok() && HeightClock::now() < deadline) {
        if (canceled && canceled()) break;
        if (pending.wait_for(20ms) != std::future_status::ready) continue;
        try {
            const auto reply = pending.get();
            if (!reply->success) {
                RCLCPP_ERROR(get_logger(), "Height rejected: %s", reply->message.c_str());
                return false;
            }
            std::istringstream input(reply->message);
            std::string token;
            input >> token;
            if (token.rfind("id=", 0) != 0) return false;
            const auto text = token.substr(3);
            size_t end = 0;
            const auto id = std::stoull(text, &end);
            if (end != text.size() || id == 0 || id > UINT32_MAX) return false;
            command_id = static_cast<uint32_t>(id);
            return true;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "Height ACK error: %s", e.what());
            return false;
        }
    }
    client->remove_pending_request(pending);
    // Removing a ROS request does NOT cancel a command already accepted downstream.
    stopHeightAsync();
    return false;
}

bool CutProfileServer::waitHeightCompletion(
    uint32_t session, uint32_t command_id, const std::string& expected_state,
    std::chrono::milliseconds timeout, const std::function<bool()>& canceled)
{
    const auto deadline = HeightClock::now() + timeout;
    while (rclcpp::ok() && HeightClock::now() < deadline) {
        if (canceled && canceled()) return false;
        std::unique_lock<std::mutex> lock(height_mutex_);
        const auto& h = height_status_;
        if (!heightValid(h) || h.session != session) return false;
        if (h.done_id == command_id) {
            if (h.done_result != 1 || h.state != expected_state || !h.referenced)
                return false;
            if (expected_state == "HOME")
                return h.position == 0 && h.switch_active && !h.tracking;
            return h.position < 0 && !h.switch_active && !h.tracking;
        }
        if (h.done_id > command_id) return false; // Another command superseded ours.
        height_cv_.wait_for(lock, 20ms);
    }
    return false;
}

bool CutProfileServer::prepareHeightAndWaitReady(
    const std::function<bool()>& canceled)
{
    if (!heightAtHomeAndReady()) return false;
    const auto session = heightSnapshot().session;
    uint32_t id = 0;
    return requestHeightCommand(height_prepare_client_, canceled, id) &&
        waitHeightCompletion(session, id, "READY",
            std::chrono::milliseconds(height_prepare_timeout_ms_), canceled);
}

bool CutProfileServer::searchHeightAndWaitForArc(
    const std::function<bool()>& canceled)
{
    const auto h = heightSnapshot();

    if (!heightValid(h) ||
        !h.referenced ||
        h.tracking ||
        h.state != "READY") {
        RCLCPP_ERROR(
            get_logger(),
            "[HEIGHT SEARCH PREFLIGHT] "
            "state=%s fault=%d referenced=%d tracking=%d",
            h.state.c_str(),
            int(h.fault),
            int(h.referenced),
            int(h.tracking));
        return false;
    }

    uint32_t id = 0;

    if (!requestHeightCommand(
            height_search_client_, canceled, id)) {
        return false;
    }

    if (!waitHeightCompletion(
            h.session,
            id,
            "HOLD",
            std::chrono::milliseconds(height_search_timeout_ms_),
            canceled)) {
        return false;
    }

    // Preserve the TorchController IGNITING -> ESTABLISHED transition.
    return torch_controller_ &&
        torch_controller_->waitForArcTransfer(250ms, canceled) ==
            TorchController::WaitResult::CONFIRMED;
}


bool CutProfileServer::setHeightTrackingAndWait(bool enabled)
{
    const auto started = HeightClock::now();
    std::shared_ptr<ServiceReplyTiming> timing;
    HeightClock::time_point acknowledged{};
    uint32_t expected_session = 0;
    const auto invalidHeight = [&](const HeightStatus& h, HeightClock::time_point at) {
        if (h.received == HeightClock::time_point{}) return "height_missing";
        if (at < h.received || at-h.received > std::chrono::milliseconds(height_status_timeout_ms_))
            return "height_fresh";
        if (!h.configured) return "height_configured";
        if (h.calibration) return "height_calibration_mode";
        if (!h.session) return "height_session_missing";
        if (h.state == "OFFLINE") return "height_offline";
        if (h.fault != 0) return "height_fault";
        if (h.state == "FAULT" || h.state == "PAUSED") return "height_state";
        return "none";
    };
    // Called outside height_mutex_. Freeze the diagnostic before console I/O.
    const auto finish = [&](bool success, const char* stage, const std::string& predicate,
                            const HeightStatus& h, HeightClock::time_point checked_at) {
        std::ostringstream detail;
        detail << std::fixed << std::setprecision(3)
            << "[HEIGHT TRACKING RESULT] enabled=" << enabled << " success=" << success
            << " stage=" << stage << " predicate=" << predicate
            << " operation=" << (timing ? timing->operation : 0)
            << " request=" << (timing ? timing->request_id.load() : -1)
            << " elapsed_ms=" << std::chrono::duration<double,std::milli>(checked_at-started).count()
            << " service_elapsed_ms=" << (timing ? timing->elapsedMs() : -1.0)
            << " reply_callback_ms=" << (timing ? timing->callbackMs() : -1.0)
            << " feedback_wait_ms=" << (acknowledged == HeightClock::time_point{} ? -1.0 :
                std::chrono::duration<double,std::milli>(checked_at-acknowledged).count())
            << " state=" << h.state << " position=" << h.position << " fault=" << h.fault
            << " configured=" << h.configured << " calibration=" << h.calibration
            << " referenced=" << h.referenced << " tracking=" << h.tracking
            << " session=" << h.session << " expected_session=" << expected_session
            << " height_age_ms=" << (h.received == HeightClock::time_point{} ? -1.0 :
                std::chrono::duration<double,std::milli>(checked_at-h.received).count())
            << " height_limit_ms=" << height_status_timeout_ms_
            << " feedback_after_ack=" << (acknowledged != HeightClock::time_point{} && h.received > acknowledged)
            << " service_wait_limit_ms=500 reply_limit_ms=1500 feedback_limit_ms=1500";
        if (success) RCLCPP_INFO(get_logger(), "%s", detail.str().c_str());
        else RCLCPP_ERROR(get_logger(), "%s", detail.str().c_str());
        return success;
    };
    const auto currentFailure = [&](const char* stage, const std::string& predicate) {
        const auto h = heightSnapshot();
        return finish(false, stage, predicate, h, HeightClock::now());
    };
    try {
    if (!height_tracking_client_ ||
        !height_tracking_client_->wait_for_service(500ms))
        return currentFailure("service_wait", "service_unavailable");
    const auto before = heightSnapshot();
    expected_session = before.session;
    const auto checked_at = HeightClock::now();
    if (!heightValid(before, checked_at))
        return finish(false, "precondition", invalidHeight(before, checked_at), before, checked_at);
    if (enabled) {
        const char* predicate = !before.referenced ? "height_referenced" :
            before.state != "HOLD" ? "height_hold" : !torch_controller_ ? "torch_present" :
            !torch_controller_->hasFreshIO() ? "torch_io_fresh" :
            torch_controller_->hasFault() ? "torch_fault" : nullptr;
        if (predicate) return finish(false, "precondition", predicate, before, checked_at);
    }
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = enabled;
    timing = std::make_shared<ServiceReplyTiming>();
    auto pending = height_tracking_client_->async_send_request(request,
        [timing](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture) { timing->received(); });
    timing->request_id.store(pending.request_id);
    const auto reply_deadline = HeightClock::now() + 1500ms;
    RCLCPP_INFO(get_logger(),
        "[HEIGHT TRACKING REQUEST] enabled=%d operation=%llu request=%lld service=%s "
        "before_state=%s before_tracking=%d session=%u callback_group=isolated_context_executor",
        int(enabled), static_cast<unsigned long long>(timing->operation),
        static_cast<long long>(pending.request_id), height_tracking_client_->get_service_name(),
        before.state.c_str(), int(before.tracking), before.session);
    if (pending.wait_until(reply_deadline) != std::future_status::ready) {
        height_tracking_client_->remove_pending_request(pending);
        return currentFailure("service_reply", "service_reply_timeout");
    }
    const auto response = pending.get();
    // Keep acknowledgement time before logging so console latency cannot make
    // a real post-ACK Nano snapshot appear pre-ACK.
    acknowledged = HeightClock::now();
    const auto callback_ms = timing->callbackMs();
    const auto waiter_ms = timing->elapsedMs();
    RCLCPP_INFO(get_logger(),
        "[HEIGHT TRACKING ACK] enabled=%d operation=%llu request=%lld success=%d "
        "service_elapsed_ms=%.3f reply_callback_ms=%.3f callback_to_waiter_ms=%.3f message='%s'",
        int(enabled), static_cast<unsigned long long>(timing->operation),
        static_cast<long long>(pending.request_id), int(response && response->success),
        waiter_ms, callback_ms, callback_ms < 0 ? -1.0 : waiter_ms-callback_ms,
        response ? response->message.c_str() : "null response");
    if (!response || !response->success)
        return currentFailure("service_reply", "service_rejected");
    const auto deadline = acknowledged + 1500ms;
    while (rclcpp::ok() && HeightClock::now() < deadline) {
        std::unique_lock<std::mutex> lock(height_mutex_);
        const auto h = height_status_;
        const auto at = HeightClock::now();
        if (!heightValid(h, at) || h.session != before.session) {
            const auto predicate = !heightValid(h, at) ? invalidHeight(h, at) : "height_session_changed";
            lock.unlock();
            return finish(false, "feedback", predicate, h, at);
        }
        // Require a later actual Nano snapshot, not the service's local flag.
        if (h.received > acknowledged && h.tracking == enabled &&
            (enabled ? (h.state == "HOLD" || h.state == "TRACK") : h.state != "TRACK")) {
            lock.unlock();
            return finish(true, "feedback", "confirmed", h, at);
        }
        height_cv_.wait_for(lock, 20ms);
    }
    const auto h = heightSnapshot();
    const auto at = HeightClock::now();
    const char* predicate = !rclcpp::ok() ? "ros_shutdown" :
        h.received <= acknowledged ? "feedback_not_after_ack" :
        h.tracking != enabled ? "tracking_flag_mismatch" :
        (enabled ? (h.state != "HOLD" && h.state != "TRACK") : h.state == "TRACK") ?
            "tracking_state_mismatch" : "feedback_deadline_elapsed";
    return finish(false, "feedback_timeout", predicate, h, at);
    } catch (const std::exception& e) {
        return currentFailure("exception", e.what());
    }
}

bool CutProfileServer::enableHeightTracking()
{
    if (!height_use_tracking_) return true;
    const bool ok = setHeightTrackingAndWait(true);
    height_tracking_expected_.store(ok);
    return ok;
}

bool CutProfileServer::disableHeightTracking()
{
    height_tracking_expected_.store(false);
    return setHeightTrackingAndWait(false);
}

bool CutProfileServer::returnHeightHomeAndWait(
    const std::function<bool()>& canceled)
{
    if ((canceled && canceled()) ||
        !torch_controller_ ||
        !torch_controller_->hasFreshIO() ||
        torch_controller_->hasFault()) {
        return false;
    }

    const auto torch = torch_controller_->snapshot();

    if (torch.command_on ||
        torch.output_on != std::optional<bool>(false) ||
        torch.transfer_detected != std::optional<bool>(false)) {
        RCLCPP_ERROR(
            get_logger(),
            "HOME denied: torch OFF is not confirmed");
        return false;
    }

    const auto h = heightSnapshot();

    // A cached HOME state cannot authorize return without fresh status.
    if (!heightValid(h))
        return false;

    // Already safely retracted and tracking is off.
    // No service round trip is needed.
    if (h.state == "HOME" &&
        h.position == 0 &&
        h.switch_active &&
        h.referenced &&
        !h.tracking) {
        height_tracking_expected_.store(false);
        return true;
    }

    // Otherwise disable tracking before any HOME motion.
    if (!disableHeightTracking())
        return false;

        const auto after_disable = heightSnapshot();

    if (!heightValid(after_disable) ||
        after_disable.tracking ||
        after_disable.session != h.session) {
        RCLCPP_ERROR(
            get_logger(),
            "HOME denied: height status invalid or session changed");
        return false;
    }

    const bool permitted_state =
        after_disable.state == "UNKNOWN" ||
        after_disable.state == "HOME" ||
        after_disable.state == "READY" ||
        after_disable.state == "HOLD";

    if (!permitted_state) {
        RCLCPP_ERROR(
            get_logger(),
            "HOME denied from state %s",
            after_disable.state.c_str());
        return false;
    }

    uint32_t command_id = 0;

    if (!requestHeightCommand(
            height_home_client_,
            canceled,
            command_id)) {
        return false;
    }

    const bool completed = waitHeightCompletion(
        after_disable.session,
        command_id,
        "HOME",
        std::chrono::milliseconds(height_home_timeout_ms_),
        canceled);

    if (!completed) {
        // A completion timeout/cancellation must not leave a
        // previously accepted seek running without this caller.
        stopHeightAsync();
        return false;
    }

    return heightAtHomeAndReady();
}

bool CutProfileServer::rearmHeightStop()
{
    std::lock_guard<std::mutex> lock(height_mutex_);
    if (height_stop_pending_) return false;
    height_stop_sent_.store(false);
    height_last_stop_request_ = HeightClock::time_point{};
    return true;
}

void CutProfileServer::resetHeightAndHome(std_srvs::srv::Trigger::Response& response)
{
    response.success = false;
    bool idle = false;
    if (!busy_.compare_exchange_strong(idle, true)) {
        response.message = "Cut/planning/recovery operation active";
        return;
    }
    struct ReleaseAdmission {
        std::atomic<bool>& busy;
        ~ReleaseAdmission() { busy.store(false); }
    } release{busy_};
    std::unique_lock<std::mutex> execution_lock(execution_mutex_, std::try_to_lock);
    if (!execution_lock.owns_lock() || motion_active_.load() || retreat_active_.load() ||
        recovery_motion_active_.load() || escape_busy_.load()) {
        response.message = "Motion/containment worker has not finished";
        return;
    }

    const auto generation = stop_generation_.load();
    const auto before = heightSnapshot();
    // Bench admission does not depend on a workpiece transform or process latch.
    // A locally latched torch fault can be cleared once OFF is confirmed below.
    const auto bench_failure = [this, generation, session = before.session]() -> std::string {
        const auto task = taskStateFreshness();
        const auto h = heightSnapshot();
        if(!rclcpp::ok()) return "ROS shutdown";
        if(escape_busy_.load()) return "containment active";
        if(stop_generation_.load()!=generation) return "stop requested";
        if(!task.fresh) return "TaskState stale age_ms="+std::to_string(task.age_ms);
        if(!task.state.supervision_valid) return "platform supervision invalid";
        if(!task.state.imu_stable) return "IMU stability not authorized";
        if(task.state.motion_fault_active) return "motion fault active";
        if(!heightCommunicationValid(h)) return "height feedback stale or disconnected";
        if(h.session!=session) return "height controller session changed";
        if(!torch_controller_) return "torch controller unavailable";
        if(!torch_controller_->hasFreshIO()) return "torch IO stale";
        const auto torch = torch_controller_->snapshot();
        if(torch.command_on) return "torch ON command active";
        if(torch.output_on!=std::optional<bool>(false)) return "torch output OFF not confirmed";
        if(torch.transfer_detected!=std::optional<bool>(false)) return "arc transfer LOW not confirmed";
        return {};
    };
    const auto bench_invalid = [&]() { return !bench_failure().empty(); };
    const auto canceled = [&]() {
        return bench_invalid() || torch_controller_->hasFault();
    };
    bool command_attempted = false;
    try {
        if (const auto why=bench_failure(); !why.empty()) throw std::runtime_error("Height recovery admission: "+why);
        if (before.active_id || before.tracking ||
            (before.state != "UNKNOWN" && before.state != "HOME" && before.state != "READY" &&
             before.state != "HOLD" && before.state != "FAULT" && before.state != "PAUSED"))
            throw std::runtime_error("Height must be stopped before RESET_FAULT");
        const auto* jmg = move_group_ ? move_group_->getRobotModel()->getJointModelGroup(planning_group_) : nullptr;
        if (!move_group_ || !jmg) throw std::runtime_error("Robot model unavailable for stationary confirmation");
        if (!recoveryRobotStationary(jmg))
            throw std::runtime_error("Robot stop unconfirmed: fresh joint velocities must span 300 ms; see ROBOT STOP UNCONFIRMED diagnostics");
        if (const auto why=bench_failure(); !why.empty()) throw std::runtime_error("Height recovery admission changed: "+why);
        if (!rearmHeightStop()) throw std::runtime_error("Previous height STOP response still pending; retry after it finishes");

        if (torch_controller_->hasFault()) {
            const auto reason = torch_controller_->faultReason();
            if (!torch_controller_->clearFault())
                throw std::runtime_error("Torch OFF fault clearance failed");
            RCLCPP_WARN(get_logger(),
                "[HEIGHT RECOVER] Local torch fault cleared for explicit homing: %s; TaskState cut fault retained",
                reason.c_str());
        }
        if (canceled()) throw std::runtime_error("Supervision changed before height reset");

        // This operation owns no cutting phase. UNKNOWN/unreferenced is the
        // expected reset state and must not trigger the cut-phase supervisor.
        height_phase_.store(HeightPhase::IDLE);
        height_tracking_expected_.store(false);
        uint32_t id = 0;
        command_attempted = true;
        RCLCPP_INFO(get_logger(), "[HEIGHT RECOVER] RESET_FAULT session=%u", before.session);
        if (!requestHeightCommand(height_reset_client_, canceled, id))
            throw std::runtime_error("RESET_FAULT request failed");
        const auto ack = HeightClock::now();
        const auto deadline = ack + 2s;
        bool confirmed = false;
        while (rclcpp::ok() && HeightClock::now() < deadline) {
            if (canceled()) throw std::runtime_error("RESET_FAULT session/supervision lost or stop requested");
            const auto h = heightSnapshot();
            if (h.received > ack && h.session == before.session && h.state == "UNKNOWN" &&
                !h.fault && !h.referenced && !h.active_id && !h.tracking) {
                confirmed = true;
                break;
            }
            std::this_thread::sleep_for(20ms);
        }
        if (!confirmed) throw std::runtime_error("RESET_FAULT status not confirmed");
        RCLCPP_INFO(get_logger(), "[HEIGHT RECOVER] RESET_FAULT confirmed; requesting HOME");
        if (!requestHeightCommand(height_home_client_, canceled, id) ||
            !waitHeightCompletion(before.session, id, "HOME",
                std::chrono::milliseconds(height_home_timeout_ms_), canceled) || canceled())
            throw std::runtime_error("HOME completion not confirmed");
        response.success = true;
        response.message = "Height reset and HOME confirmed; TaskState cut fault retained, no cut resumed";
        RCLCPP_INFO(get_logger(), "[HEIGHT RECOVER] HOME confirmed session=%u command=%u", before.session, id);
    } catch (const std::exception& error) {
        if (command_attempted) stopHeightAsync();
        response.message = error.what();
        RCLCPP_ERROR(get_logger(), "[HEIGHT RECOVER FAILED] %s", error.what());
    }
}

void CutProfileServer::stopHeightAsync()
{
    height_tracking_expected_.store(false);
    if (!height_stop_client_ || !height_stop_client_->service_is_ready()) return;
    HeightStatus h;
    {
        std::lock_guard<std::mutex> lock(height_mutex_);
        const auto now = HeightClock::now();
        if (height_stop_sent_.load() || height_stop_pending_) return;
        // First STOP is immediate. A failed request retries at most once per
        // second, rather than on every 20 ms supervision tick.
        if (height_last_stop_request_ != HeightClock::time_point{} &&
            now - height_last_stop_request_ < 1s) return;
        height_stop_sent_.store(true);
        height_stop_pending_ = true;
        height_last_stop_request_ = now;
        h = height_status_;
    }
    RCLCPP_ERROR(get_logger(),
        "[HEIGHT STOP REQUEST] phase=%d state=%s fault=%d referenced=%d session=%u cut_stop=%d",
        int(height_phase_.load()), h.state.c_str(), h.fault, int(h.referenced), h.session,
        int(cut_stop_requested_.load()));
    const auto completed = [this](bool success) {
        std::lock_guard<std::mutex> lock(height_mutex_);
        if (!success) height_stop_sent_.store(false);
        height_stop_pending_ = false;
    };
    try {
        height_stop_client_->async_send_request(
            std::make_shared<std_srvs::srv::Trigger::Request>(),
            [this, completed](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
                try {
                    const auto reply = future.get();
                    completed(reply && reply->success);
                    if (!reply || !reply->success)
                        RCLCPP_ERROR(get_logger(), "[HEIGHT STOP REJECTED] %s; retry interval=1000ms",
                            reply ? reply->message.c_str() : "empty response");
                } catch (const std::exception& error) {
                    completed(false);
                    RCLCPP_ERROR(get_logger(), "[HEIGHT STOP RESPONSE ERROR] %s", error.what());
                }
            });
    } catch (const std::exception& error) {
        completed(false);
        RCLCPP_ERROR(get_logger(), "[HEIGHT STOP SEND ERROR] %s", error.what());
    }
}


bool CutProfileServer::heightCommunicationValid(
    const HeightStatus& h, HeightClock::time_point at) const
{
    return h.received != HeightClock::time_point{} &&
        at >= h.received && at - h.received <=
            std::chrono::milliseconds(
                height_status_timeout_ms_) &&
        h.configured &&
        !h.calibration &&
        h.session != 0 &&
        h.state != "OFFLINE";
}







void CutProfileServer::superviseHeight()
{
    const auto phase = height_phase_.load();
    if (phase == HeightPhase::IDLE)
        return;

    HeightStatus h;
    HeightClock::time_point checked_at, last_callback;
    uint64_t rx_count, callbacks, rejected;
    double max_gap_ms, callback_gap_ms, max_callback_gap_ms;
    {
        // State, counters and the check time describe the same cache snapshot.
        std::lock_guard<std::mutex> lock(height_mutex_);
        h = height_status_;
        checked_at = HeightClock::now();
        rx_count = height_status_rx_count_;
        max_gap_ms = height_status_max_gap_ms_;
        callbacks = height_callback_count_;
        rejected = height_rejected_count_;
        last_callback = height_last_callback_;
        callback_gap_ms = height_callback_gap_ms_;
        max_callback_gap_ms = height_max_callback_gap_ms_;
    }
    const double callback_age_ms = last_callback == HeightClock::time_point{}
        ? -1.0 : std::chrono::duration<double, std::milli>(
            checked_at - last_callback).count();

    const double age_ms =
        h.received == HeightClock::time_point{}
            ? -1.0
            : std::chrono::duration<double, std::milli>(
                  checked_at - h.received).count();

    const bool stale =
        age_ms < 0.0 || age_ms > height_status_timeout_ms_;

    const bool invalid = !heightValid(h, checked_at);
    const bool unreferenced = !h.referenced;
    const bool session_changed =
        h.session != height_cycle_session_.load();

    const bool wrong_cut_state =
        phase == HeightPhase::CUT &&
        h.state != "HOLD" && h.state != "TRACK";

    const bool tracking_lost =
        phase == HeightPhase::CUT &&
        height_tracking_expected_.load() &&
        !h.tracking;

    // An existing stop requires containment, but is not itself
    // evidence of a newly occurring height fault.
    if (cut_stop_requested_.load()) {
        stopHeightAsync();
        return;
    }

    const bool bad =
        invalid || unreferenced || session_changed ||
        wrong_cut_state || tracking_lost;

    if (!bad)
        return;

    // STOP may report STOPPED if the torch monitor detects loss before firmware;
    // newer firmware otherwise preserves its initiating ARC_UNSTABLE fault.
    // Accept only that expected stopped state while completing entry shutdown;
    // freshness, reference and session checks still run at their usual limits.
    if(phase==HeightPhase::ENTRY_STOP && flange_entry_interrupted_ && !stale &&
        !unreferenced && !session_changed && heightCommunicationValid(h,checked_at) &&
        h.state=="FAULT" && (h.fault==9 || (h.fault==4 && residual_arc_active_) || (h.fault==1 && height_stop_sent_)) &&
        torch_controller_ && torch_controller_->hasFreshIO() && !torch_controller_->hasFault()) return;

    // SEARCH_END is a measured absence of arc at this recut entry, not an IO
    // timeout. Only a fresh, referenced, unchanged session with transfer LOW
    // may enter the preapproved bounded recut recovery path.
    if(phase==HeightPhase::SEARCH && residual_arc_active_ && !stale && !session_changed &&
        h.referenced && heightCommunicationValid(h,checked_at) && h.state=="FAULT" && h.fault==4 &&
        torch_controller_ && torch_controller_->hasFreshIO() && !torch_controller_->hasFault() &&
        torch_controller_->snapshot().transfer_detected==std::optional<bool>(false)) {
        stopFlangeBacktrack();return;
    }

    // Firmware ARC_UNSTABLE (9) can arrive before the torch monitor's transfer
    // grace expires. Recognize it only during the armed initial back-cut, with
    // fresh corroborating transfer-low and an unchanged height session. Stop
    // motion/output immediately; never absorb stale IO, session changes or any
    // other height fault into the canned entry sequence.
    if(phase==HeightPhase::CUT && !stale && !session_changed && h.referenced &&
        heightCommunicationValid(h,checked_at) && h.state=="FAULT" && h.fault==9 &&
        torch_controller_ && ((flange_entry_interrupted_ && torch_controller_->hasFreshIO() &&
        !torch_controller_->hasFault()) || torch_controller_->interruptEntryArcLoss())) return;

    // Atomic with respect to explicit stop requests/recovery arming.
    const char* height_predicate=stale?"height_status_stale":
        session_changed?"height_session_changed":unreferenced?"height_unreferenced":
        invalid?"height_status_invalid":wrong_cut_state?"height_wrong_cut_state":
        "height_tracking_permission_lost";
    const bool first = latchObservedMotionStop(height_predicate);

    if (first) {
        if (torch_controller_)
            torch_controller_->requestOutputOff();

        RCLCPP_ERROR(
            get_logger(),
            "[HEIGHT FIRST FAILURE] "
            "phase=%d state=%s age_ms=%.1f limit_ms=%d "
            "stale=%d invalid=%d referenced=%d fault=%d "
            "configured=%d session=%u expected_session=%u "
            "wrong_cut_state=%d tracking_lost=%d "
            "rx_count=%llu max_rx_gap_ms=%.1f "
            "callbacks=%llu rejected=%llu callback_age_ms=%.1f "
            "callback_gap_ms=%.1f max_callback_gap_ms=%.1f "
            "timestamp_check=callback_receive_only",
            static_cast<int>(phase),
            h.state.c_str(),
            age_ms,
            height_status_timeout_ms_,
            int(stale),
            int(invalid),
            int(h.referenced),
            h.fault,
            int(h.configured),
            h.session,
            height_cycle_session_.load(),
            int(wrong_cut_state),
            int(tracking_lost),
            static_cast<unsigned long long>(rx_count),
            max_gap_ms,
            static_cast<unsigned long long>(callbacks),
            static_cast<unsigned long long>(rejected),
            callback_age_ms,
            callback_gap_ms,
            max_callback_gap_ms);
    }

    stopHeightAsync();

    if (first && move_group_)
        move_group_->stop();
}

CutProfileServer::MotionOutcome CutProfileServer::executeCut(
    motion::ExecutableCut& cut,
    const std::shared_ptr<GoalHandleCutProfile> goal_handle,
    const std::string& source_plan_id)
{
    struct ClearHeightPhase {
        std::atomic<HeightPhase>& phase;
        std::atomic<bool>& residual;
        ~ClearHeightPhase() { phase.store(HeightPhase::IDLE);residual.store(false); }
    } clear_height_phase{height_phase_,residual_arc_active_};
    residual_arc_active_.store(cut.residual_arc_retry);
    if (!torch_controller_) return MotionOutcome::FAILED;
    auto& torch = *torch_controller_;
    const auto canceled = [&]() {
        return !rclcpp::ok() || goal_handle->is_canceling() ||
            cut_stop_requested_.load();
    };
    if (canceled() || torch.hasFault() || !torch.hasFreshIO())
        return MotionOutcome::FAILED;
    const auto before = torch.snapshot();
    if (before.command_on || before.output_on != std::optional<bool>(false) ||
        before.transfer_detected != std::optional<bool>(false)) return MotionOutcome::FAILED;

    if (!rearmHeightStop()) {
        RCLCPP_ERROR(get_logger(), "Height STOP response still pending; cut not started");
        return MotionOutcome::FAILED;
    }
    hb_robot_interfaces::msg::KerfProcessHistory history;
    history.header.frame_id=move_group_->getRobotModel()->getModelFrame();history.header.stamp=now();
    history.cut_id=goal_handle->get_goal()->cut_id;history.plan_id=source_plan_id;
    history.feature_id=cut.name;history.execution_version=execution_version_;
    history.geometry_version=execution_state_.geometry_version;history.pose_version=execution_state_.pose_version;
    // Snapshot the executed geometry, including the recut interval and local transform.
    const auto recorded_plan=stored_plans_.find(source_plan_id);
    if(recorded_plan!=stored_plans_.end()) {
        const auto& stored=recorded_plan->second;
        if(!stored.local_context.context_id.empty()) history.cut_pose=stored.local_context.estimate.pose;
        else {std::lock_guard<std::mutex> lock(estimate_mutex_);history.cut_pose=latest_estimate_.pose;}
        for(const auto& f:stored.geometry.cut_features) if(f.name==cut.name) {
            FeatureCoordinates c(f);
            history.feature_start.x=c.start.x();history.feature_start.y=c.start.y();
            history.feature_end.x=c.end.x();history.feature_end.y=c.end.y();
            history.feature_inward.x=c.inward.x();history.feature_inward.y=c.inward.y();
            history.feature_geometry_valid=true;
        }
        history.attempted_intervals=stored.intervals;
        if(history.attempted_intervals.empty()) {
            hb_robot::recovery::Interval whole;whole.segment_id=cut.name;whole.s0=0;whole.s1=1;
            history.attempted_intervals.push_back(whole);
        }
    }
    KerfProcessRecorder process_record(history,[this,&torch] {
        hb_robot_interfaces::msg::KerfProcessSample sample;const auto stamp=now();sample.stamp=stamp;
        const auto data=torch.snapshot();sample.io_stamp=data.stamp;
        sample.io_valid=torch.hasFreshIO() && data.output_on.has_value() && data.transfer_detected.has_value();
        sample.output_on=data.output_on.value_or(false);sample.transfer=data.transfer_detected.value_or(false);
        sample.cutting_state=torch.state()==TorchController::State::CUTTING;
        sample.analog_valid=data.analog_value.has_value() && std::isfinite(*data.analog_value);
        sample.analog_input_value=data.analog_value.value_or(0);sample.analog_domain=data.analog_domain.value_or(0);
        sample.arc_voltage_valid=data.arc_voltage_v.has_value() && std::isfinite(*data.arc_voltage_v);
        sample.arc_voltage_v=data.arc_voltage_v.value_or(0);
        if(planning_scene_monitor_ && planning_scene_monitor_->getStateMonitor()) {
            const auto current=planning_scene_monitor_->getStateMonitor()->getCurrentStateAndTime();
            sample.joint_stamp=current.second;
            const double age=(stamp-current.second).seconds();
            // Validate each stream independently. Offline inference pairs this
            // measured FK pose with retained IO at joint_stamp, not the newest
            // IO snapshot at recorder wake-up. These are evidence bounds only.
            sample.position_valid=current.first && current.second.nanoseconds()>0 &&
                age>=-.005 && age<=.25;
            if(current.first) {
                current.first->update();const auto p=current.first->getGlobalLinkTransform(plasma_link_).translation();
                sample.tcp_position.x=p.x();sample.tcp_position.y=p.y();sample.tcp_position.z=p.z();
                const Eigen::Vector3d axis=-current.first->getGlobalLinkTransform(plasma_link_).linear().col(2);
                sample.torch_axis.x=axis.x();sample.torch_axis.y=axis.y();sample.torch_axis.z=axis.z();
            }
        }
        return sample;
    });
    if(kerf_process_recording_) process_record.start();
    height_tracking_expected_.store(false);
    MotionOutcome outcome = MotionOutcome::FAILED;
    bool normal = false;
    bool idle=false,homed=false;
    flange_entry_interrupted_.store(false);flange_tail_active_.store(false);
    torch.armEntryArcLoss(false);
    for(unsigned attempt=0;attempt<2;++attempt) {
    outcome=MotionOutcome::FAILED;
    normal=false;bool tail_started=false,forward_completed=false;
    torch.setActiveSegment(cut.name);
    try {
        do {
            if (!returnHeightHomeAndWait(canceled)) {
                RCLCPP_ERROR(get_logger(), "[CUT] Initial height HOME check failed");
                break;
            }

            if (canceled()) break;

            publishFeedback(goal_handle, cut.name + ": waiting for camera flap close acknowledgement");
            if (!setFlapClosed(true, canceled)) {
                RCLCPP_ERROR(get_logger(), "[CUT] Flap close failed");
                break;
            }
            height_cycle_session_.store(heightSnapshot().session);
            height_phase_.store(HeightPhase::PREP);
            if (!prepareHeightAndWaitReady(canceled)) break;

            height_phase_.store(HeightPhase::IGNITION);
            publishFeedback(goal_handle, cut.name + ": ignition");
            // Write before submission: a failed/missing ON reply is uncertain,
            // never evidence that no physical ignition happened.
            stored_plans_.at(source_plan_id).ignition_requested=true;
            if (torch.requestIgnition(1500ms, canceled) != TorchCommandResult::CONFIRMED)
                break;
            height_phase_.store(HeightPhase::SEARCH);
            if (!searchHeightAndWaitForArc(canceled) || canceled()) {
                const auto h=heightSnapshot();
                if(cut.residual_arc_retry && !canceled() && heightCommunicationValid(h) &&
                    h.referenced && h.session==height_cycle_session_.load() && h.state=="FAULT" && h.fault==4 &&
                    torch.hasFreshIO() && !torch.hasFault() &&
                    torch.snapshot().transfer_detected==std::optional<bool>(false)) stopFlangeBacktrack();
                break;
            }
            if (!torch.markCutting()) break;
            height_phase_.store(HeightPhase::CUT);
            if(cut.residual_arc_retry) torch.armEntryArcLoss(true);

            const auto pierce_until = HeightClock::now() +
                std::chrono::milliseconds(height_pierce_dwell_ms_);
            while (HeightClock::now() < pierce_until && !canceled() && !torch.hasFault() && !flange_entry_interrupted_)
                std::this_thread::sleep_for(10ms);
            if(flange_entry_interrupted_) break; // Never dispatch tracking/motion after the arc-stop callback.
            const bool ros_stopped_before_tracking = !rclcpp::ok();
            const bool goal_canceled_before_tracking = goal_handle->is_canceling();
            const bool cut_stopped_before_tracking = cut_stop_requested_.load();
            const bool stopped_before_tracking = ros_stopped_before_tracking ||
                goal_canceled_before_tracking || cut_stopped_before_tracking;
            const bool torch_fault_before_tracking = torch.hasFault();
            if (stopped_before_tracking || torch_fault_before_tracking) {
                RCLCPP_ERROR(get_logger(),
                    "[CUT DISPATCH REJECTED] stage=before_tracking feature=%s predicate=%s "
                    "canceled_or_stopped=%d torch_fault=%d cut_goal_submitted=0 %s",
                    cut.name.c_str(), ros_stopped_before_tracking ? "ros_shutdown" :
                    goal_canceled_before_tracking ? "goal_canceling" :
                    cut_stopped_before_tracking ? "cut_stop_requested" : "torch_fault",
                    int(stopped_before_tracking), int(torch_fault_before_tracking), torch.diagnostic().c_str());
                break;
            }
            if (!enableHeightTracking()) {
                RCLCPP_ERROR(get_logger(),
                    "[CUT DISPATCH REJECTED] stage=tracking_enable feature=%s "
                    "predicate=tracking_handshake_failed cut_goal_submitted=0; see HEIGHT TRACKING RESULT",
                    cut.name.c_str());
                break;
            }

            if(kerf_process_recording_) process_record.markDispatched();
            if(attempt==0 && cut.flange_backtrack) {
                const bool retry_available=cut.flange_reentry_forward && !cut.flange_retry_used;
                torch.armEntryArcLoss(retry_available);
                RCLCPP_INFO(get_logger(),"[FLANGE ENTRY PHASE] feature=%s phase=back_cut retry_armed=%d",cut.name.c_str(),int(retry_available));
                outcome=executeMotion(*cut.flange_backtrack,goal_handle,cut.name+": initial back-cut");
                // Do not start the forward leg while transfer is already low
                // at the reversal. The existing loss-grace monitor owns the
                // event; this bounded wait does not extend that grace period.
                if(outcome==MotionOutcome::SUCCESS && !flange_entry_interrupted_) {
                    const auto until=HeightClock::now()+std::chrono::duration<double>(torch.transferLossGraceSeconds())+100ms;
                    bool established=false;
                    while(!canceled() && !torch.hasFault() && !flange_entry_interrupted_ && HeightClock::now()<until) {
                        if(torch.completeEntryBacktrack()) {established=true;break;}
                        std::this_thread::sleep_for(10ms);
                    }
                    if(!established) outcome=MotionOutcome::FAILED;
                }
                torch.armEntryArcLoss(cut.residual_arc_retry);
                if(outcome==MotionOutcome::SUCCESS && !flange_entry_interrupted_ && !canceled() && !torch.hasFault()) {
                    RCLCPP_INFO(get_logger(),"[FLANGE ENTRY PHASE] feature=%s phase=forward_traverse retry_armed=%d",cut.name.c_str(),int(cut.residual_arc_retry));
                    outcome=executeMotion(*cut.flange_forward,goal_handle,cut.name+": forward traverse");
                    forward_completed=outcome==MotionOutcome::SUCCESS;
                } else {
                    // Back-cut controller SUCCESS is not completion of the cut.
                    // Arc loss can arrive with that result; preserve the entry
                    // interruption for shutdown/re-entry, never enter the tail.
                    outcome=MotionOutcome::FAILED;
                    RCLCPP_INFO(get_logger(),"[FLANGE ENTRY PHASE] feature=%s phase=entry_shutdown entry_interrupted=%d forward_completed=0 tail_started=0; reentry evaluated after confirmed shutdown",cut.name.c_str(),int(flange_entry_interrupted_.load()));
                }
            } else {
                const auto& path=attempt ? *cut.flange_reentry_forward : cut.process.cut;
                if(attempt) {
                    hb_robot_interfaces::msg::CutAxisTrajectory axis;
                    axis.header.frame_id=move_group_->getRobotModel()->getModelFrame();axis.header.stamp=now();
                    axis.cut_id=history.cut_id;axis.plan_id=source_plan_id;axis.feature_id=cut.name;
                    axis.execution_version=execution_version_;axis.geometry_version=execution_state_.geometry_version;
                    axis.pose_version=execution_state_.pose_version;axis.tcp_link=plasma_link_;
                    axis.start_state=path.start_state_;axis.trajectory=path.trajectory_;
                    if(cut.flange_tail) axis.trajectory=motion::spliceStoppedTrajectories(axis.trajectory,cut.flange_tail->trajectory_);
                    axis.trajectory.joint_trajectory.header=axis.header;axis_trajectory_pub_->publish(axis);
                    RCLCPP_INFO(get_logger(),"[PROCESS RETRY PHASE] feature=%s scope=%s phase=reentry_forward_only retry=1/1 arc_recovery_armed=%d",cut.name.c_str(),cut.residual_arc_retry?"recut_interval":"flange_entry",int(cut.residual_arc_retry));
                }
                outcome=executeMotion(path,goal_handle,cut.name+(attempt ? ": re-entry forward-only" : ": cut"));
                forward_completed=outcome==MotionOutcome::SUCCESS;
            }
            if(forward_completed && outcome==MotionOutcome::SUCCESS && !flange_entry_interrupted_ &&
                cut.flange_tail && !canceled() && !torch.hasFault()) {
                tail_started=true;flange_tail_active_.store(true);
                torch.armEntryArcLoss(true);
                RCLCPP_INFO(get_logger(),"[FLANGE TAIL PHASE] feature=%s phase=cut_tail forward_completed=1 extension_mm=%.3f return=saved_endpoint; no restart on tail arc loss",cut.name.c_str(),1000*cut.parameters.flange_lead_out_m);
                outcome=executeMotion(*cut.flange_tail,goal_handle,cut.name+": flange lead-out tail");
                if(outcome==MotionOutcome::SUCCESS && !flange_entry_interrupted_) {
                    const auto until=HeightClock::now()+std::chrono::duration<double>(torch.transferLossGraceSeconds())+100ms;
                    bool established=false;
                    while(!canceled() && !torch.hasFault() && !flange_entry_interrupted_ && HeightClock::now()<until) {
                        if(torch.completeEntryBacktrack()) {established=true;break;}
                        std::this_thread::sleep_for(10ms);
                    }
                    if(!established) outcome=MotionOutcome::FAILED;
                }
                torch.armEntryArcLoss(false);
            }
            // Retain delayed joint samples during the existing shutdown wait.
            // Their source timestamps can still belong to the last cut segment.
            normal = forward_completed && outcome == MotionOutcome::SUCCESS &&
                !flange_entry_interrupted_ && !canceled() && !torch.hasFault();
        } while (false);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "Cut exception: %s", e.what());
    }

    torch.armEntryArcLoss(false);
    // Recorder remains passive through shutdown; never join before output OFF.
    bool tracking_off = false;
    if (normal) {
        // Normal completion: stop corrections before removing the arc.
        tracking_off = disableHeightTracking();
        normal = tracking_off && !canceled() && !torch.hasFault();
    }
    if (!normal) {
        // Interrupted cut: OFF precedes every potentially blocking height wait.
        torch.requestOutputOff();
        stopHeightAsync();
    }
    const bool off = torch.requestShutdown(1500ms) == TorchCommandResult::CONFIRMED;
    idle = off && torch.finishCut();
    if(!tail_started && !normal && attempt==0 && flange_entry_interrupted_ && cut.flange_reentry_forward &&
        !cut.flange_retry_used && off && idle && !canceled() && !torch.hasFault()) {
        // Consume before any reset/movement. Never transfer this retry to the
        // BT's InspectKerf/PlanRecut cycle or automatically clear safety latches.
        cut.flange_retry_used=true;
        RCLCPP_WARN(get_logger(),"[FLANGE ENTRY RETRY] feature=%s retry=1/1 decision=forward_only_after_entry_arc_loss back_cut_success_required=0 forward_completed=%d tail_started=0 inspection_between_attempts=0",cut.name.c_str(),int(forward_completed));
        if(prepareFlangeReentry(cut,source_plan_id,goal_handle)) {
            flange_entry_interrupted_.store(false);
            continue;
        }
    }
    if(cut.residual_arc_retry && !tail_started && !normal && attempt==1 && flange_entry_interrupted_ &&
        off && idle && !canceled() && !torch.hasFault()) {
        if(prepareFlangeReentry(cut,source_plan_id,goal_handle,false,true)) {
            cut.residual_retry_exhausted=true;
            outcome=MotionOutcome::SUCCESS;normal=true;tracking_off=true;
            flange_entry_interrupted_.store(false);
            RCLCPP_WARN(get_logger(),"[RECUT RETRY EXHAUSTED] feature=%s attempts=2/2 process=UNRESOLVED exit=checked_saved_endpoint next=retained_retract_and_station inspection_between_intervals=0 next_interval_approval=required",cut.name.c_str());
        }
    }
    if(tail_started && (normal || flange_entry_interrupted_) && off && idle && !canceled() && !torch.hasFault()) {
        if(prepareFlangeReentry(cut,source_plan_id,goal_handle,true)) {
            outcome=MotionOutcome::SUCCESS;normal=true;tracking_off=true;
            flange_entry_interrupted_.store(false);
        } else {outcome=MotionOutcome::FAILED;normal=false;}
    }
    flange_tail_active_.store(false);
    process_record.requestStop(); // Keep one evidence history across both entry attempts.
    homed = false;
    if (normal && tracking_off && idle && !canceled()) {
        height_phase_.store(HeightPhase::RETURN);
        homed = returnHeightHomeAndWait(canceled);
    }
    if (!homed) {
        torch.requestOutputOff();
        stopHeightAsync();
    }
    break;
    } // At most one conditional retry; inspection runs after this action ends.

    if(kerf_process_recording_) {
        try {kerf_process_pub_->publish(process_record.finish(true,outcome==MotionOutcome::SUCCESS && !cut.residual_retry_exhausted));}
        catch(const std::exception& e) {RCLCPP_WARN(get_logger(),"[KERF PROCESS RECORD] %s",e.what());}
    }
    height_phase_.store(HeightPhase::IDLE);
    torch.setActiveSegment("");
    if (goal_handle->is_canceling()) return MotionOutcome::CANCELED;
    if (!homed || !idle || canceled()) return MotionOutcome::FAILED;
    publishFeedback(goal_handle, cut.name + ": waiting for camera flap open acknowledgement");
    if (!setFlapClosed(false, canceled)) return MotionOutcome::FAILED;
    return outcome;
}


    CutProfileServer::MotionOutcome CutProfileServer::executeCuttingPlan(motion::ExecutablePlan& executable_plan_,
                const std::shared_ptr<GoalHandleCutProfile>goal_handle){

        for (auto& cut: executable_plan_.cuts){
            // Publish the stored executable (including relocalization/recut),
            // never reconstruct orientation from a nominal surface normal.
            hb_robot_interfaces::msg::CutAxisTrajectory axis_path;
            axis_path.plan_id=executable_plan_.plan_id;axis_path.feature_id=cut.name;
            axis_path.cut_id=goal_handle->get_goal()->cut_id;axis_path.tcp_link=plasma_link_;
            axis_path.execution_version=execution_version_;
            axis_path.geometry_version=execution_state_.geometry_version;axis_path.pose_version=execution_state_.pose_version;
            axis_path.start_state=cut.process.cut.start_state_;
            axis_path.trajectory=cut.process.cut.trajectory_;
            if(cut.flange_tail) axis_path.trajectory=motion::spliceStoppedTrajectories(axis_path.trajectory,cut.flange_tail->trajectory_);
            axis_path.header.frame_id=move_group_->getRobotModel()->getModelFrame();
            axis_path.header.stamp=now();
            if(!axis_path.trajectory.joint_trajectory.points.empty()) {
                axis_path.trajectory.joint_trajectory.header=axis_path.header;
                axis_trajectory_pub_->publish(axis_path);
                RCLCPP_INFO(get_logger(),"[TORCH AXIS PATH] plan=%s feature=%s points=%zu link=%s source=executable_planned_fk",
                    axis_path.plan_id.c_str(),cut.name.c_str(),axis_path.trajectory.joint_trajectory.points.size(),plasma_link_.c_str());
            }
            active_segment_=cut.name;
            RCLCPP_INFO(
            get_logger(),
            "Starting cut: %s",
            cut.name.c_str());

            auto run = [&](const auto& plan, const std::string& phase){
                const bool transit=phase=="transit in"||phase=="return inspection station"||phase=="return home";
                if(transit) {
                    planning_scene_monitor::LockedPlanningSceneRO locked(planning_scene_monitor_);
                    const auto stored=stored_plans_.find(executable_plan_.plan_id);
                    const auto context=stored==stored_plans_.end()?CutLocalContext{}:stored->second.local_context;
                    const auto scene=motion::workpieceTransitScene(localCutScene(locked->diff(),context),
                        get_parameter("transit.workpiece_clearance_m").as_double());
                    std::string why;
                    if(!motion::checkedJointPath(plan.trajectory_,scene,planning_group_,why)) {
                        RCLCPP_ERROR(get_logger(),"[CUT TRANSIT DISPATCH REJECT] feature=%s phase=%s predicate=%s",
                            cut.name.c_str(),phase.c_str(),why.c_str());
                        return MotionOutcome::REJECTED;
                    }
                }
                return executeMotion(
                    plan,goal_handle,cut.name+": " + phase
                );
            };


            auto outcome = run(cut.transit_in,"transit in");
            if(outcome != MotionOutcome::SUCCESS){
                return outcome;
            }
            outcome = run(cut.process.approach,"approach");
            RCLCPP_INFO(
                get_logger(),
                "[CUT SEQUENCE] Approach finished: "
                "feature=%s outcome=%d stop=%d",
                cut.name.c_str(),
                static_cast<int>(outcome),
                static_cast<int>(cut_stop_requested_.load()));
            if(outcome != MotionOutcome::SUCCESS){
                return outcome;
            }
            RCLCPP_INFO(
                get_logger(),
                "[CUT SEQUENCE] Entering height/torch sequence: %s",
                cut.name.c_str());
            outcome = process_enabled_ ? executeCut(cut,goal_handle,executable_plan_.plan_id) : run(cut.process.cut,"cut (torch disabled)");
            if(outcome != MotionOutcome::SUCCESS){
                return outcome;
            }

            if(!process_enabled_ && cut.flange_tail) {
                outcome=run(*cut.flange_tail,"tail (torch disabled)");
                if(outcome!=MotionOutcome::SUCCESS) return outcome;
                outcome=run(*cut.flange_tail_return,"tail return (torch disabled)");
                if(outcome!=MotionOutcome::SUCCESS) return outcome;
            }
            outcome = run(cut.process.retract,"retract");
            if(outcome != MotionOutcome::SUCCESS){
                return outcome;
            }
            ++completed_segments_;
            if(cut.retain_residual_exit) {
                if(process_enabled_) {
                    const auto t=torch_controller_->snapshot();
                    if(!heightAtHomeAndReady()||!torch_controller_->hasFreshIO()||t.command_on||
                        t.output_on!=std::optional<bool>(false)||t.transfer_detected!=std::optional<bool>(false)) {
                        RCLCPP_ERROR(get_logger(),"[RECUT HOLD REJECT] torch OFF and height HOME required");
                        return MotionOutcome::REJECTED;
                    }
                }
                stored_plans_.at(executable_plan_.plan_id).residual_hold_reached=true;
                RCLCPP_INFO(get_logger(),"[RECUT LOCAL HOLD] feature=%s at=checked_residual_end torch=OFF height=HOME next_interval_approval=required escape_route=retained; saved_station_return=deferred_until_batch_end",
                    cut.name.c_str());
            } else if (cut.transit_out) {
                outcome = run(*cut.transit_out, relocalize_cut_ ? "return inspection station" : "return home");
                if (outcome != MotionOutcome::SUCCESS) return outcome;
            }
            

         }
         return MotionOutcome::SUCCESS;
        }

    void CutProfileServer::execute(const std::shared_ptr<GoalHandleCutProfile> goal_handle){

        const auto planning_stop_generation = stop_generation_.load();
        std::lock_guard<std::mutex> execution_lock(execution_mutex_);      

        //un pack / get the goal
        auto const goal = goal_handle->get_goal();

        if(!goal->plan_id.empty()) {
            executeStored(goal->plan_id,goal_handle); // stored plan id 
            return;
        }

        PlanningCancellationScope planning_scope([this, goal_handle, planning_stop_generation] {
            return !rclcpp::ok() || goal_handle->is_canceling() || escape_busy_.load() ||
                stop_generation_.load() != planning_stop_generation;
        });
        checkPlanningCancellation();

        //make empty result
        auto result = std::make_shared<CutProfile::Result>();

        {
        std::lock_guard<std::mutex> approval_lock(
            approval_mutex_);
            motion_approved_ = false;
            motion_rejected_ = false;
        }

        // handy lamba expressions 

        auto fail = [&](uint8_t code, const std::string& message)
        {
            result->success = false;
            result->message = message;
            releaseGoalAdmission();
            goal_handle->abort(result);
        };

        // ----------------------------------------------------
        // 1. Acquire one accepted workpiece identity and
        //    one matching TaskState version snapshot.
        // ----------------------------------------------------

        TaskState planning_versions;

        if (!readFreshTaskState(planning_versions) ||
            !planning_versions.scene_valid ||
            !planning_versions.workpiece_pose_valid ||
            !planning_versions.supervision_valid ||
            !planning_versions.imu_stable ||
            planning_versions.motion_fault_active ||
            planning_versions.process_fault_active)
        {
            fail(
                0,
                "No valid supervised TaskState "
                "for cutting planning");
            return;
        }

        if (goal->geometry_version !=
                planning_versions.geometry_version ||
            goal->pose_version !=
                planning_versions.pose_version ||
            goal->scene_version !=
                planning_versions.scene_version)
        {
            fail(
                0,
                "Cut goal versions do not match "
                "the authoritative TaskState");
            return;
        }

        publishFeedback(
            goal_handle,
            "acquiring accepted workpiece");

        const auto reference_opt =
            latestWorkpieceReference();

        if (!reference_opt)
        {
            fail(
                0,
                "No TaskState-accepted workpiece reference");
            return;
        }

        // This is the reference used for the entire
        // planning operation. Never silently substitute
        // a newer estimate midway through planning.
        const WorkpieceReference reference =
            *reference_opt;

        const std::string reference_id =
            hb_robot_skills::workpiece::referenceId(
                reference);

        if (reference_id.empty() ||
            reference_id != planning_versions.scene_id)
        {
            fail(
                0,
                "Accepted workpiece identity does not "
                "match TaskState.scene_id");
            return;
        }

        if (reference.estimate.profile_name.empty() ||
            reference.estimate.header.frame_id.empty() ||
            reference.cloud.data.empty())
        {
            fail(
                0,
                "Accepted workpiece reference is malformed");
            return;
        }

        const auto estimate =
            reference.estimate;

        RCLCPP_INFO(
            get_logger(),
            "Accepted workpiece: "
            "id=%s profile=%s "
            "geometry=%llu pose=%llu scene=%llu",
            reference_id.c_str(),
            estimate.profile_name.c_str(),
            static_cast<unsigned long long>(
                planning_versions.geometry_version),
            static_cast<unsigned long long>(
                planning_versions.pose_version),
            static_cast<unsigned long long>(
                planning_versions.scene_version));

        // ----------------------------------------------------
        // 2. Load the profile geometry.
        // ----------------------------------------------------

        publishFeedback(
            goal_handle,
            "loading accepted profile geometry");

        const auto profile_opt =
            hb_perception::ProfileLibrary::find(
                estimate.profile_name);

        if (!profile_opt)
        {
            fail(
                0,
                "Accepted profile is missing from "
                "the profile library: " +
                estimate.profile_name);
            return;
        }

        // ----------------------------------------------------
        // 3. Acquire the current robot state.
        // ----------------------------------------------------

        motion::CutRequest request;

        request.standoff = goal->standoff;
        request.ang_tol = goal->ang_tol;
        request.pos_tol = goal->pos_tol;

        auto current_state =
            move_group_->getCurrentState(2.0);

        if (!current_state)
        {
            fail(
                0,
                "Cannot obtain current robot state");
            return;
        }

        current_state->update();

        {
            std::lock_guard<std::mutex> lock(
                debug_segments_mutex);

            debug_segs_.clear();
        }

        clearCollisionDebug();

        moveit::core::RobotState
            arbitrary_start_state =
                *current_state;



        // Independent plans must use the actual SRDF home,
        // never the current robot configuration.
        moveit::core::RobotState inspection_home(
            move_group_->getRobotModel());

        inspection_home.setToDefaultValues();

        const auto* home_jmg =
            move_group_->getRobotModel()->getJointModelGroup(
                planning_group_);

        if (!home_jmg) {
            fail(0, "Unknown planning group for inspection_home");
            return;
        }

        const auto& home_names =
            home_jmg->getDefaultStateNames();

        if (std::find(
                home_names.begin(),
                home_names.end(),
                inspection_home_state_) == home_names.end()) {
            fail(0, "SRDF home state is missing: " + inspection_home_state_);
            return;
        }

        inspection_home.setToDefaultValues(
            home_jmg, inspection_home_state_);

        inspection_home.update();

        // ----------------------------------------------------
        // 4. Obtain the authoritative MoveIt workpiece.
        // ----------------------------------------------------

        publishFeedback(
            goal_handle,
            "synchronizing authoritative cutting scene");

        moveit::planning_interface::
            PlanningSceneInterface psi;

        const auto objects =
            psi.getObjects({
                "inspection_workpiece",
                "wk_workpiece_collision"
            });

        // if (objects.count(
        //         "inspection_workpiece") != 0)
        // {
        //     fail(
        //         0,
        //         "Temporary inspection collision "
        //         "geometry is still present");
        //     return;
        // }

        const auto object_it =
            objects.find(
                "wk_workpiece_collision");

        if (object_it == objects.end())
        {
            fail(
                0,
                "Authoritative workpiece collision "
                "mesh is missing");
            return;
        }

        // Make a local copy. Do not mutate the
        // authoritative object returned by MoveIt.
        moveit_msgs::msg::CollisionObject object =
            object_it->second;

        std::string validation_error;

        if (!hb_robot_skills::workpiece::consistent(
                object,
                reference,
                validation_error))
        {
            fail(
                0,
                "Accepted reference and MoveIt mesh "
                "disagree: " + validation_error);
            return;
        }

        // ----------------------------------------------------
        // 5. Refresh and detach the planning scene.
        // ----------------------------------------------------

        const SceneRefreshPolicy refresh_policy{
            static_cast<int>(get_parameter("planning.scene_refresh_attempts").as_int()),
            std::chrono::milliseconds(get_parameter("planning.scene_refresh_retry_delay_ms").as_int())};
        const auto refresh_started=std::chrono::steady_clock::now();
        const auto refresh_guard=[&] {
            checkPlanningCancellation();
            TaskState live;
            if(!readFreshTaskState(live) || !live.scene_valid || !live.workpiece_pose_valid ||
               !live.supervision_valid || !live.imu_stable || live.motion_fault_active || live.process_fault_active ||
               !hb_robot::recovery::sameVersions(live,planning_versions) ||
               live.scene_id!=planning_versions.scene_id || live.cut_environment_id!=planning_versions.cut_environment_id)
                throw std::runtime_error("Planning scene refresh invalidated: supervision, freshness or captured scene identity changed");
        };
        const auto refreshed=retrySceneRefresh(refresh_policy,[&] {
            return planning_scene_monitor_->requestPlanningSceneState("/get_planning_scene");
        },refresh_guard,[&](std::chrono::milliseconds delay) {
            const auto until=std::chrono::steady_clock::now()+delay;
            while(std::chrono::steady_clock::now()<until) {refresh_guard();std::this_thread::sleep_for(20ms);}
        },[&](const char* phase,int attempt) {
            RCLCPP_INFO(get_logger(),"[CUT SCENE REFRESH] action=%s parent=%s phase=%s attempt=%d/%d elapsed_ms=%.1f scene=%llu; read_only=1 retained_intervals=%zu",
                goal->parent_plan_id.empty()?"PlanCut":"PlanRecut",goal->parent_plan_id.c_str(),phase,attempt,refresh_policy.attempts,
                std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-refresh_started).count(),
                static_cast<unsigned long long>(planning_versions.scene_version),goal->intervals.size());
        });
        if(!refreshed.confirmed) {
            fail(0,"Could not synchronize the MoveIt planning scene after "+std::to_string(refreshed.attempts)+
                " bounded attempts; no motion dispatched, residual queue retained; Resume retries planning");
            return;
        }
        // The request may have waited several seconds; plan from fresh measured
        // joints, never from the pre-request cached position at the last residual.
        current_state=move_group_->getCurrentState(2.0);
        if(!current_state) {fail(0,"Cannot obtain current robot state after scene refresh");return;}
        current_state->update();refresh_guard();
        arbitrary_start_state=*current_state;

        planning_scene::PlanningScenePtr
            scene_snapshot;

        {
            planning_scene_monitor::
                LockedPlanningSceneRO locked(
                    planning_scene_monitor_);

            if (!locked)
            {
                fail(
                    0,
                    "Cannot lock the planning scene");
                return;
            }

            scene_snapshot = locked->diff();
            scene_snapshot->decoupleParent();
        }

        if (!scene_snapshot)
        {
            fail(
                0,
                "Failed to create planning snapshot");
            return;
        }

        // Remove any stale temporary geometry from
        // the local snapshot. The authoritative
        // MoveIt scene was checked above.
        // scene_snapshot
        //     ->getWorldNonConst()
        //     ->removeObject(
        //         "inspection_workpiece");

        // Replace the snapshot's workpiece object
        // with the one just read from MoveIt.
        //
        // This avoids trusting an older local PSM
        // copy merely because the object ID matches.
        scene_snapshot
            ->getWorldNonConst()
            ->removeObject(
                "wk_workpiece_collision");

        object.operation =
            moveit_msgs::msg::
                CollisionObject::ADD;

        if (!scene_snapshot
                 ->processCollisionObjectMsg(object))
        {
            fail(
                0,
                "Could not install the authoritative "
                "workpiece into the planning snapshot");
            return;
        }

        if (!prepareCuttingScene(scene_snapshot)) {
            fail(0, "Cutting scene normalization failed");
            return;
        }

        // ----------------------------------------------------
        // 6. Validate reference pose against mesh pose.
        // ----------------------------------------------------

        if (object.meshes.size() != 1 ||
            object.mesh_poses.size() != 1 ||
            !scene_snapshot->knowsFrameTransform(
                object.header.frame_id) ||
            !scene_snapshot->knowsFrameTransform(
                estimate.header.frame_id))
        {
            fail(
                0,
                "Cannot resolve workpiece mesh and "
                "profile estimate frames");
            return;
        }

        Eigen::Isometry3d object_pose =
            Eigen::Isometry3d::Identity();

        Eigen::Isometry3d mesh_pose =
            Eigen::Isometry3d::Identity();

        Eigen::Isometry3d estimate_pose =
            Eigen::Isometry3d::Identity();

        tf2::fromMsg(
            object.pose,
            object_pose);

        tf2::fromMsg(
            object.mesh_poses.front(),
            mesh_pose);

        tf2::fromMsg(
            estimate.pose,
            estimate_pose);

        const Eigen::Isometry3d scene_from_mesh =
            scene_snapshot->getFrameTransform(
                object.header.frame_id) *
            object_pose *
            mesh_pose;

        const Eigen::Isometry3d scene_from_estimate =
            scene_snapshot->getFrameTransform(
                estimate.header.frame_id) *
            estimate_pose;

        if (!scene_from_mesh.matrix().allFinite() ||
            !scene_from_estimate.matrix().allFinite())
        {
            fail(
                0,
                "Nonfinite authoritative workpiece pose");
            return;
        }

        const double position_error =
            (scene_from_mesh.translation() -
             scene_from_estimate.translation()).norm();

        const double rotation_error =
            (scene_from_mesh.linear() -
             scene_from_estimate.linear()).norm();

        RCLCPP_INFO(
            get_logger(),
            "Workpiece snapshot validation: "
            "id=%s position_error=%.4f mm "
            "rotation_matrix_error=%.8f",
            reference_id.c_str(),
            position_error * 1000.0,
            rotation_error);

        if (position_error > 1e-4 ||
            rotation_error > 1e-4)
        {
            fail(
                0,
                "Accepted reference and authoritative "
                "extrusion pose disagree");
            return;
        }

        // ----------------------------------------------------
        // 7. Validate the detached planning snapshot.
        // ----------------------------------------------------

        const auto* world =
            scene_snapshot->getWorld().get();

        if (!world ||
            world->hasObject(
                "inspection_workpiece") ||
            !world->hasObject(
                "wk_workpiece_collision"))
        {
            fail(
                0,
                "Final cutting snapshot is incomplete");
            return;
        }

        // ----------------------------------------------------
        // 8. Recheck TaskState after scene acquisition.
        // ----------------------------------------------------

        TaskState refreshed_versions;

        if (!readFreshTaskState(
                refreshed_versions) ||
            !hb_robot::recovery::sameVersions(
                planning_versions,
                refreshed_versions) ||
            refreshed_versions.scene_id !=
                reference_id ||
            !refreshed_versions.scene_valid ||
            !refreshed_versions.workpiece_pose_valid ||
            !refreshed_versions.supervision_valid ||
            !refreshed_versions.imu_stable ||
            refreshed_versions.motion_fault_active ||
            refreshed_versions.process_fault_active)
        {
            fail(
                0,
                "Workpiece or scene changed while "
                "acquiring the planning snapshot");
            return;
        }

        RCLCPP_INFO(
            get_logger(),
            "Authoritative cutting snapshot ready: "
            "reference=%s geometry=%llu "
            "pose=%llu scene=%llu",
            reference_id.c_str(),
            static_cast<unsigned long long>(
                planning_versions.geometry_version),
            static_cast<unsigned long long>(
                planning_versions.pose_version),
            static_cast<unsigned long long>(
                planning_versions.scene_version));

        publishFeedback(
            goal_handle,
            "authoritative cutting snapshot ready");

        if(cut_planning_mode_==CutPlanningMode::Independent && !goal->intervals.empty()) {
            try {
                planRetainedResidual(*goal,*result,planning_versions,*current_state,scene_snapshot,
                    [&]{checkPlanningCancellation();return false;});
                checkPlanningCancellation();
                releaseGoalAdmission();
                goal_handle->succeed(result);
            } catch(const std::exception& error) {
                checkPlanningCancellation();
                fail(0,std::string("[recut_reuse] ")+error.what());
            }
            return;
        }

        // Continue with the existing geometry planner.

        RCLCPP_INFO(get_logger(), "cut entering geo planner");
        auto geometry=*profile_opt;
        if(!goal->intervals.empty()) {
          const auto parent=stored_plans_.find(goal->parent_plan_id);
          if(parent==stored_plans_.end() || parent->second.cut_id!=goal->cut_id ||
             parent->second.versions.geometry_version!=planning_versions.geometry_version) {
            fail(0,"Unknown parent cut or changed reference geometry");return;
          }
          // Regenerate process entry/exit from original geometry. Never execute a
          // trajectory slice: piercing, standoff, IK and collision checks run again.
          geometry=parent->second.geometry;
          std::vector<hb_perception::ProfileCutFeature> selected;
          std::set<std::string> seen;
          for(const auto& interval:goal->intervals) {
            if(!seen.insert(interval.segment_id).second) {fail(0,"Merge residual bins per feature first");return;}
            auto feature=std::find_if(geometry.cut_features.begin(),geometry.cut_features.end(),
              [&](const auto& f){return f.name==interval.segment_id;});
            const auto executed_feature=std::find_if(parent->second.executable.cuts.begin(),
              parent->second.executable.cuts.end(),[&](const auto& c){return c.name==interval.segment_id;});
            if(feature==geometry.cut_features.end() ||
               executed_feature==parent->second.executable.cuts.end()) {
              fail(0,"Residual feature not in original planned path");return;
            }
            const auto previous=std::count_if(attempted_[goal->cut_id].begin(),attempted_[goal->cut_id].end(),
                [&](const auto& used){return hb_robot::recovery::overlaps(interval,used);});
            RCLCPP_INFO(get_logger(),
                "[RECUT INTERVAL] stage=planning parent=%s feature=%s s0=%.6f s1=%.6f overlapping_attempts=%zu allowed=1",
                goal->parent_plan_id.c_str(),interval.segment_id.c_str(),interval.s0,interval.s1,
                static_cast<std::size_t>(previous));
            auto part=*feature;
            if(part.type==hb_perception::ProfileCutFeatureType::Web) {
              const Eigen::Vector2f tangent=(part.end-part.start).normalized();
              part.start+=0.5f*request.torch_diameter*tangent;
              part.end-=0.5f*request.torch_diameter*tangent;
            }
            const Eigen::Vector2f delta=part.end-part.start;
            part.end=part.start+static_cast<float>(interval.s1)*delta;
            part.start+=static_cast<float>(interval.s0)*delta;
            selected.push_back(part);
          }
          geometry.cut_features=std::move(selected);
          request.torch_diameter=0; // End clearance was applied before interval slicing.
        }
        checkPlanningCancellation();
        const auto plan_opt = cut_planner_->plan(estimate,geometry,request,*current_state,scene_snapshot);
        checkPlanningCancellation();
        if(!plan_opt){
           fail(0,"planner_failed");
           return;
        }
        const motion::CutPlan plan = *plan_opt;
        RCLCPP_INFO(get_logger(),"generated %zu cut segments",plan.segments.size());

        std::vector<std::vector<motion::ProcessCandidate>> candidates_by_segment;
        candidates_by_segment.reserve(plan.segments.size());
        const auto& candidate_reference =
            cut_planning_mode_ == CutPlanningMode::Independent
                ? inspection_home
                : arbitrary_start_state;
        for (const auto& segment : plan.segments)
            {

                checkPlanningCancellation();
                RCLCPP_INFO(get_logger(), "Segment: %s generating candidates", segment.name.c_str());





                auto generated = process_generator_->generate(
                    segment,
                    candidate_reference,
                    scene_snapshot
                );

               checkPlanningCancellation();
               RCLCPP_INFO(get_logger(),"Segment: %s generated %zu candidates",
               segment.name.c_str(), generated.candidates.size());
               RCLCPP_INFO(get_logger(),
                   "Process sampling: attempts=%zu, IK=%zu, collision=%zu, bounds=%zu, jump=%zu, TCP=%zu, duplicates=%zu",
                   generated.stats.attempts, generated.stats.ik_failures, generated.stats.collision_failures,
                   generated.stats.joint_limit_failures, generated.stats.joint_jump_failures,
                   generated.stats.tcp_error_failures, generated.stats.duplicate_candidates);
               if(!goal->intervals.empty()) {
                 const auto& parent=stored_plans_.at(goal->parent_plan_id);
                 const auto old=std::find_if(parent.executable.cuts.begin(),parent.executable.cuts.end(),
                   [&](const auto& c){return c.name==segment.name;});
                 const auto interval=std::find_if(goal->intervals.begin(),goal->intervals.end(),
                   [&](const auto& i){return i.segment_id==segment.name;});
                 if(old!=parent.executable.cuts.end() && interval!=goal->intervals.end()) {
                   const auto& trajectory=old->process.cut.trajectory_.joint_trajectory;
                   if(!trajectory.points.empty()) {
                     // Sample index is only a warm-start heuristic, not a claim
                     // that time or joint distance equals Cartesian arc length.
                     const size_t index=static_cast<size_t>(interval->s0*(trajectory.points.size()-1));
                     const auto& positions=trajectory.points[index].positions;
                     if(positions.size()==trajectory.joint_names.size()) {
                       auto seeded=segment;
                       seeded.direction_solutions.clear(); // Preserve the executed-parent warm start.
                       seeded.start_state=std::make_shared<moveit::core::RobotState>(arbitrary_start_state);
                       for(size_t j=0;j<positions.size();++j)
                         seeded.start_state->setVariablePosition(trajectory.joint_names[j],positions[j]);
                       seeded.start_state->update();
                       checkPlanningCancellation();
                       auto warm=process_generator_->generate(seeded,candidate_reference,scene_snapshot);
                       checkPlanningCancellation();
                       generated.candidates.insert(generated.candidates.end(),
                         std::make_move_iterator(warm.candidates.begin()),std::make_move_iterator(warm.candidates.end()));
                     }
                   }
                 }
               }


               if (generated.candidates.empty() &&
                    cut_planning_mode_ ==
                        CutPlanningMode::Monolithic) {
                    fail(0, "no process candidates generated");
                    return;
                }

                candidates_by_segment.push_back(
                    std::move(generated.candidates));

            }
        checkPlanningCancellation();
        // Publish sampled entry/retract branches even if subsequent transit
        // search fails. These are hints, never executable inspection plans.
        hb_robot_interfaces::msg::CutInspectionSeeds inspection_seeds;
        inspection_seeds.header.frame_id = move_group_->getPlanningFrame();
        inspection_seeds.header.stamp = now();
        inspection_seeds.cut_id = goal->cut_id;
        inspection_seeds.profile_name = estimate.profile_name;
        inspection_seeds.planning_group = planning_group_;
        inspection_seeds.geometry_version = planning_versions.geometry_version;
        inspection_seeds.pose_version = planning_versions.pose_version;
        const auto* seed_group = move_group_->getRobotModel()->getJointModelGroup(planning_group_);
        for (std::size_t i=0; i<candidates_by_segment.size(); ++i) {
            for (const auto& candidate : candidates_by_segment[i]) {
                for (const auto& state : {candidate.entry, candidate.exit}) {
                    if (!state) continue;
                    sensor_msgs::msg::JointState joints;
                    joints.name = seed_group->getVariableNames();
                    state->copyJointGroupPositions(seed_group, joints.position);
                    inspection_seeds.features.push_back(plan.segments[i].name);
                    inspection_seeds.states.push_back(std::move(joints));
                }
            }
        }
        inspection_seeds_pub_->publish(inspection_seeds);

        RCLCPP_INFO(get_logger(), "starting cut graph planner");

        

            const bool independent =
                cut_planning_mode_ == CutPlanningMode::Independent;

            const std::string batch_id =
                independent
                    ? "cut_batch_" + std::to_string(++next_batch_)
                    : "";

            std::vector<motion::ExecutablePlan> ready_plans;

            if (independent) {
                const auto batch = cut_graph_planner_->planIndependent(
                    plan,
                    candidates_by_segment,
                    inspection_home,
                    batch_id,
                    estimate.profile_name);

                checkPlanningCancellation();
                result->batch_id = batch_id;

                for (const auto& feature : batch.features) {
                    hb_robot_interfaces::msg::CutFeaturePlan status;

                    status.feature_id = feature.feature_id;

                    if (!feature.executable) {
                        status.status =
                            hb_robot_interfaces::msg::CutFeaturePlan::UNPLANNABLE;

                        status.message = feature.failure_reason;

                        RCLCPP_WARN(
                            get_logger(),
                            "[CUT BATCH] feature=%s unplannable: %s",
                            feature.feature_id.c_str(),
                            feature.failure_reason.c_str());
                    } else {
                        status.status =
                            hb_robot_interfaces::msg::CutFeaturePlan::READY;

                        status.message = "Home-to-home trajectory planned";

                        motion::ExecutablePlan single;
                        single.plan_id =
                            batch_id + "/" + feature.feature_id;
                        single.estimate_id = estimate.profile_name;
                        single.cuts.push_back(*feature.executable);

                        ready_plans.push_back(std::move(single));
                    }

                    result->feature_plans.push_back(
                        std::move(status));
                }
            } 
            else {
                auto executable = cut_graph_planner_->plan(
                    plan,
                    candidates_by_segment,
                    inspection_home,
                    "cut_plan_001",
                    estimate.profile_name,
                    &arbitrary_start_state);

                checkPlanningCancellation();
                if (!executable) {
                    fail(0, "could not connect cutting operations");
                    return;
                }

                ready_plans.push_back(std::move(*executable));
            }

            const auto& stats = cut_graph_planner_->statistics();

            RCLCPP_INFO(
                get_logger(),
                "graph planning: tested=%zu process_fail=%zu "
                "transit_in_fail=%zu transit_out_fail=%zu accepted=%zu",
                stats.candidates_tested,
                stats.process_failures,
                stats.transit_in_failures,
                stats.transit_out_failures,
                stats.accepted_candidates);

            if (ready_plans.empty()) {
                result->cut_id = goal->cut_id;
                result->parent_plan_id = goal->parent_plan_id;

                for (const auto& segment : plan.segments)
                    result->required_segments.push_back(segment.name);

                fail(0, "No executable feature plans generated");
                return;
            }




        ////////////////////////////////////////////////////////////////////    
        // auto executable_opt = cut_graph_planner_->plan(
        //    plan,
        //    candidates_by_segment,
        //    arbitrary_start_state,
        //    "cut_plan_001" ,
        //    estimate.profile_name
        // );

        // RCLCPP_INFO(get_logger(), "returned  cut graph planner");
        // if(!executable_opt){
        //     fail(0,"could not connect cutting operations");
        //     return;
        // }
        // motion::ExecutablePlan executable_plan_ = std::move(*executable_opt);
        // const auto& stats = cut_graph_planner_->statistics();
        // RCLCPP_INFO(get_logger(),
        // "graph planning: tested %zu, process fail %zu, "
        // "transit_in_fail: %zu, transit_out_fail: %zu, accepted: %zu",
        // stats.candidates_tested,
        // stats.process_failures,
        // stats.transit_in_failures,
        // stats.transit_out_failures,
        // stats.accepted_candidates);
        ////////////////////////////////////////////////////////////////////

            using Plan =
            moveit::planning_interface::MoveGroupInterface::Plan;

        moveit_msgs::msg::DisplayTrajectory display_msg;
        display_msg.model_id =
            move_group_->getRobotModel()->getName();

        auto appendPlan = [&](const Plan& phase,
                            const std::string& name) -> bool {
            const auto& jt = phase.trajectory_.joint_trajectory;

            if (jt.joint_names.empty() || jt.points.empty()) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Empty trajectory: %s",
                    name.c_str());
                return false;
            }

            display_msg.trajectory.push_back(
                phase.trajectory_);

            return true;
        };

        const auto& first =
            ready_plans.front().cuts.front().transit_in;

        display_msg.trajectory_start = first.start_state_;

        if (display_msg.trajectory_start.joint_state.name.empty()) {
            moveit::core::robotStateToRobotStateMsg(
                independent
                    ? inspection_home
                    : arbitrary_start_state,
                display_msg.trajectory_start);
        }

        bool valid = true;

        for (const auto& executable : ready_plans) {
            for (const auto& cut : executable.cuts) {
                valid &= appendPlan(
                    cut.transit_in,
                    cut.name + "/transit_in");

                valid &= appendPlan(
                    cut.process.approach,
                    cut.name + "/approach");

                valid &= appendPlan(
                    cut.process.cut,
                    cut.name + "/cut");

                valid &= appendPlan(
                    cut.process.retract,
                    cut.name + "/retract");

                if (cut.transit_out) {
                    valid &= appendPlan(
                        *cut.transit_out,
                        cut.name + "/return_home");
                } else if (independent) {
                    valid = false;
                    RCLCPP_ERROR(
                        get_logger(),
                        "Independent cut %s has no return-home trajectory",
                        cut.name.c_str());
                }
            }
        }

        if (!valid) {
            fail(0, "Empty or incomplete cutting trajectories");
            return;
        }

        display_traj_pub_->publish(display_msg);
        if(!relocalize_cut_) batch_traj_pub_->publish(display_msg);

        RCLCPP_INFO(
            get_logger(),
            "Published %zu cutting trajectories",
            display_msg.trajectory.size());










            RCLCPP_INFO(get_logger(), "published %zu cutting traj", display_msg.trajectory.size());
            
        
       

        publishVisualization(plan,estimate.header.frame_id);
        publishFeedback(goal_handle,"visualizing, cut plan ready");

        checkPlanningCancellation();
        
        TaskState current_versions;

        const bool permitted =
            taskPermitsExecution(&current_versions);

        const bool current =
            permitted &&
            hb_robot::recovery::sameVersions(
                planning_versions,
                current_versions) &&
            current_versions.scene_id == reference_id;

        



        

        if (!current)
        {
            RCLCPP_WARN(
                get_logger(),
                "Cut candidate is not executable: "
                "planned geometry=%llu pose=%llu scene=%llu "
                "current geometry=%llu pose=%llu scene=%llu "
                "reference=%s current_reference=%s",
                static_cast<unsigned long long>(
                    planning_versions.geometry_version),
                static_cast<unsigned long long>(
                    planning_versions.pose_version),
                static_cast<unsigned long long>(
                    planning_versions.scene_version),
                static_cast<unsigned long long>(
                    current_versions.geometry_version),
                static_cast<unsigned long long>(
                    current_versions.pose_version),
                static_cast<unsigned long long>(
                    current_versions.scene_version),
                reference_id.c_str(),
                current_versions.scene_id.c_str());
        }

        // const auto id="cut_plan_"+std::to_string(++next_plan_);
        // // Keep original geometry even for a recovery plan, so future interval
        // // coordinates always refer to the initial feature, never to a prior slice.
        // stored_plans_[id]=StoredPlan{executable_plan_,*profile_opt,planning_versions,
        //   goal->cut_id,goal->parent_plan_id,goal->intervals,false};
        // for(const auto& segment:plan.segments) result->required_segments.push_back(segment.name);
        // result->plan_id=id;
        // result->cut_id=goal->cut_id;
        // result->parent_plan_id=goal->parent_plan_id;
        // if(goal->execute && !skip_motion_) {
        //     executeStored(id,goal_handle);
        //     return;
        // }
        // result->success=true;
       
        // std::ostringstream summary;
        // summary << "Candidate stored for geometry=" << planning_versions.geometry_version
        //         << ", pose=" << planning_versions.pose_version << ", scene=" << planning_versions.scene_version;
        // if(current) summary << "; execution requires live checks";
        // else summary << "; execution blocked at preview completion (current geometry="
        //              << current_versions.geometry_version << ", pose=" << current_versions.pose_version
        //              << ", scene=" << current_versions.scene_version << ", " << current_versions.status_message << ")";
        // result->message=summary.str();

        // RCLCPP_INFO(
        //     get_logger(),
        //     "[CUT HANDOFF] Planning finished "
        //     "plan_id='%s'; publishing result",
        //     result->plan_id.c_str());

        // // Release admission before the BT can observe SUCCESS.
        // releaseGoalAdmission();

        // goal_handle->succeed(result);
        // The complete requested feature set remains authoritative,
// even when only some features were planned successfully.
        for (const auto& segment : plan.segments) {
            result->required_segments.push_back(segment.name);
        }

        result->cut_id = goal->cut_id;
        result->parent_plan_id = goal->parent_plan_id;

        for (auto& executable : ready_plans) {
            const std::string id =
                "cut_plan_" + std::to_string(now().nanoseconds()) + "_" + std::to_string(++next_plan_);

            executable.plan_id = id;

            // Preserve original geometry for recovery interval slicing.
            StoredPlan stored{
                std::move(executable),
                *profile_opt,
                planning_versions,
                goal->cut_id,
                goal->parent_plan_id,
                goal->intervals,
                false
            };

            // If you added StoredPlan::batch_id, assign it here.
            // stored.batch_id = batch_id;

            // Retain the requested process speed for local adaptation and residual reuse,
            // including plans created with relocalization disabled.
            for (auto& cut : stored.executable.cuts) {
                const auto segment = std::find_if(plan.segments.begin(), plan.segments.end(),
                    [&](const auto& item) { return item.name == cut.name; });
                if (segment == plan.segments.end())
                    throw std::runtime_error("Missing process feature type for " + cut.name);
                cut.parameters = motion::processParamsForFeature(
                    cut_process_params_, segment->type, web_cut_speed_m_s_);
                RCLCPP_INFO(get_logger(), "[CUT PROCESS PLAN] plan=%s feature=%s speed_source=%s cut_speed_m_s=%.6f (%.3f mm/s); retained for relocalization and recuts",
                    id.c_str(), cut.name.c_str(),
                    segment->type == hb_perception::ProfileCutFeatureType::Web ? "web_cut_speed_m_s" : "cut_speed_m_s",
                    cut.parameters.cut_speed_m_s, 1000.0 * cut.parameters.cut_speed_m_s);
            }
            if(relocalize_cut_) {
                try {
                    stored.station=relocalizer_->planStation(stored.executable.cuts.front(),stored.geometry,
                        estimate,planning_versions,goal->cut_id,id,scene_snapshot,
                        [&]{return goal_handle->is_canceling() || stop_generation_.load()!=planning_stop_generation;});
                } catch(const std::exception& error) {
                    checkPlanningCancellation();
                    RCLCPP_ERROR(get_logger(),"[CUT STATION FAILED] feature=%s nominal_cut_planned=1 reason=%s",
                        stored.executable.cuts.front().name.c_str(),error.what());
                    for(auto& status:result->feature_plans) if(status.feature_id==stored.executable.cuts.front().name) {
                        status.status=hb_robot_interfaces::msg::CutFeaturePlan::UNPLANNABLE;
                        status.message=std::string("Pre-cut station: ")+error.what();status.plan_id.clear();
                    }
                    continue;
                }
            }

            const std::string feature_name =
                independent
                    ? stored.executable.cuts.front().name
                    : "";

            if (independent) {
                stored.intervals.erase(
                    std::remove_if(stored.intervals.begin(), stored.intervals.end(),
                        [&](const auto& interval) {
                            return interval.segment_id != feature_name;
                        }),
                    stored.intervals.end());
            }

            stored_plans_.emplace(
                id, std::move(stored));

            if (independent) {
                auto status = std::find_if(
                    result->feature_plans.begin(),
                    result->feature_plans.end(),
                    [&](const auto& item) {
                        return item.feature_id == feature_name &&
                            item.status ==
                                hb_robot_interfaces::msg::
                                    CutFeaturePlan::READY;
                    });

                if (status == result->feature_plans.end()) {
                    fail(0, "Internal feature result mismatch");
                    return;
                }

                status->plan_id = id;
                status->relocalize_cut = relocalize_cut_;

                RCLCPP_INFO(
                    get_logger(),
                    "[CUT BATCH] feature=%s stored plan=%s",
                    feature_name.c_str(),
                    id.c_str());
            } else {
                result->plan_id = id;
            }
        }

        if (!independent &&
            goal->execute &&
            !skip_motion_) {
            checkPlanningCancellation();
            planning_scope.clear();
            executeStored(result->plan_id, goal_handle);
            return;
        }

        result->success = true;
        // Put the branches actually selected by the cut graph ahead of raw IK
        // samples. InspectCut must not fill its seed quota from discarded cuts.
        auto selected_seeds=inspection_seeds;
        selected_seeds.features.clear();selected_seeds.states.clear();
        for(const auto& feature:result->feature_plans) {
            const auto found=stored_plans_.find(feature.plan_id);
            if(found==stored_plans_.end()) continue;
            for(const auto& cut:found->second.executable.cuts) {
                for(const auto& endpoint:std::vector<std::pair<const moveit::planning_interface::MoveGroupInterface::Plan*,bool>>{
                    {&cut.process.approach,false},{&cut.process.retract,true}}) {
                    const auto& path=endpoint.first->trajectory_.joint_trajectory;
                    if(path.points.empty()) continue;
                    moveit::core::RobotState state(move_group_->getRobotModel());
                    moveit::core::robotStateMsgToRobotState(endpoint.first->start_state_,state);
                    const auto& point=endpoint.second?path.points.back():path.points.front();
                    for(size_t j=0;j<path.joint_names.size();++j)
                        state.setVariablePosition(path.joint_names[j],point.positions.at(j));
                    sensor_msgs::msg::JointState joints;joints.name=seed_group->getVariableNames();
                    state.copyJointGroupPositions(seed_group,joints.position);
                    selected_seeds.features.push_back(cut.name);selected_seeds.states.push_back(std::move(joints));
                }
            }
        }
        const auto selected_seed_count=selected_seeds.states.size();
        const std::set<std::string> selected_features(selected_seeds.features.begin(),selected_seeds.features.end());
        // A discarded IK branch for a planned feature must not become an
        // alternative inspection branch. Keep raw hints only for unplanned features.
        for(size_t i=0;i<inspection_seeds.states.size();++i) {
            if(selected_features.count(inspection_seeds.features[i])) continue;
            selected_seeds.features.push_back(inspection_seeds.features[i]);
            selected_seeds.states.push_back(inspection_seeds.states[i]);
        }
        selected_seeds.header.stamp=now();inspection_seeds_pub_->publish(selected_seeds);
        RCLCPP_INFO(get_logger(),"[CUT INSPECTION SEEDS] selected_endpoints=%zu sampled_fallbacks=%zu; selected cut branches first",
            selected_seed_count,selected_seeds.states.size()-selected_seed_count);
        if(relocalize_cut_) {
            TaskState live;
            if(!taskPermitsExecution(&live) || !hb_robot::recovery::sameVersions(live,planning_versions) ||
                live.scene_id!=planning_versions.scene_id || live.cut_environment_id!=planning_versions.cut_environment_id) {
                fail(0,"Parent reference/scene changed while planning feature inspection stations");return;
            }
            moveit_msgs::msg::DisplayTrajectory complete;
            complete.model_id=move_group_->getRobotModel()->getName();
            const auto append=[&](const auto& p) {
                if(complete.trajectory.empty()) complete.trajectory_start=p.start_state_;
                complete.trajectory.push_back(p.trajectory_);
            };
            for(const auto& feature:result->feature_plans) {
                if(feature.plan_id.empty()) continue;
                const auto& stored=stored_plans_.at(feature.plan_id);
                const auto& station=*stored.station;
                const auto& cut=stored.executable.cuts.front();
                append(station.to_station);append(station.station_to_entry);
                append(cut.process.approach);append(cut.process.cut);append(cut.process.retract);
                append(station.exit_to_station);
                CutRelocalizer::Plan home;home.start_state_=station.context.home_start;
                home.trajectory_=station.context.home_trajectory;append(home);
            }
            if(complete.trajectory.empty()) result->success=false;
            else {
                batch_traj_pub_->publish(complete);
                display_traj_pub_->publish(complete);
                RCLCPP_INFO(get_logger(),"[CUT PREVIEW] batch=/cut_profile/batch_preview phases=%zu; active approval=/display_planned_path",
                    complete.trajectory.size());
            }
        }

        std::ostringstream summary;

        if (independent) {
            const auto ready = std::count_if(
                result->feature_plans.begin(),
                result->feature_plans.end(),
                [](const auto& feature) {
                    return feature.status ==
                        hb_robot_interfaces::msg::
                            CutFeaturePlan::READY;
                });

            summary
                << "Independent batch " << batch_id
                << ": " << ready << "/"
                << result->feature_plans.size()
                << " features planned";

            if (ready != result->feature_plans.size())
                summary << "; task remains incomplete";
        } else {
            summary << "Candidate stored";
        }

        summary
            << "; geometry=" << planning_versions.geometry_version
            << " pose=" << planning_versions.pose_version
            << " scene=" << planning_versions.scene_version;

        if (!current)
            summary << "; execution requires renewed TaskState validation";

        result->message = summary.str();

        RCLCPP_INFO(
            get_logger(),
            "[CUT HANDOFF] %s",
            result->message.c_str());

        releaseGoalAdmission();
        goal_handle->succeed(result);
    }


    void CutProfileServer::clearCollisionDebug()
{
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;

    clear.action =
        visualization_msgs::msg::Marker::DELETEALL;

    array.markers.push_back(clear);

    collision_debug_pub_->publish(array);
}
    
    void CutProfileServer::publishCandidateVisualization(const motion::CutSegment segment){
        motion::CutPlan debug_plan;
        debug_plan.profile_name = "debug_";
        {
        std::lock_guard<std::mutex>lock(debug_segments_mutex);
            debug_segs_[segment.name] = segment;

            debug_plan.segments.reserve(debug_segs_.size());

            for( const auto& [name,cached_seg]: debug_segs_){
                debug_plan.segments.push_back(cached_seg);
            }
            
        }
        visualization_pub_->publish(makeVisualization(debug_plan,move_group_->getPlanningFrame()));
    }
    
    namespace
{

geometry_msgs::msg::Point
toPoint(const Eigen::Vector3d& p)
{
    geometry_msgs::msg::Point msg;
    msg.x = p.x();
    msg.y = p.y();
    msg.z = p.z();
    return msg;
}

visualization_msgs::msg::Marker
makeArrow(
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    const std::string& ns,
    int id,
    const Eigen::Vector3d& origin,
    const Eigen::Vector3d& direction,
    double length)
{
    visualization_msgs::msg::Marker marker;

    marker.header.frame_id = frame_id;
    marker.header.stamp = stamp;

    marker.ns = ns;
    marker.id = id;

    marker.type =
        visualization_msgs::msg::Marker::ARROW;

    marker.action =
        visualization_msgs::msg::Marker::ADD;

    marker.points.push_back(
        toPoint(origin));

    marker.points.push_back(
        toPoint(
            origin +
            direction.normalized() * length));

    marker.scale.x = 0.001;
    marker.scale.y = 0.001;
    marker.scale.z = 0.010;

    marker.color.a = 1.0;

    return marker;
}


/*
 * Draw the process-relevant part of the tool frame.
 *
 * makeToolPose() convention:
 *
 *   X = cut tangent
 *   Z = surface normal / torch axis
 *
 * Green = tangent
 * Red   = surface normal
 */


void drawFrame(
    visualization_msgs::msg::MarkerArray& array,
    const Eigen::Isometry3d& pose,
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    const std::string& ns,
    int& id,
    double length = 0.04,
    double alpha = 1.0    
)
{
    const Eigen::Vector3d origin =
        pose.translation();

    const Eigen::Vector3d tangent =
        pose.linear().col(0);

    const Eigen::Vector3d normal =
        pose.linear().col(2);


    auto tangent_arrow =
        makeArrow(
            frame_id,
            stamp,
            ns + "_tangent",
            id++,
            origin,
            tangent,
            length);

    tangent_arrow.color.r = 0.0;
    tangent_arrow.color.g = 1.0;
    tangent_arrow.color.b = 0.0;
    tangent_arrow.color.a = alpha;

    array.markers.push_back(
        std::move(tangent_arrow));


    auto normal_arrow =
        makeArrow(
            frame_id,
            stamp,
            ns + "_normal",
            id++,
            origin,
            normal,
            length);

    normal_arrow.color.r = 1.0;
    normal_arrow.color.g = 0.0;
    normal_arrow.color.b = 0.0;
    normal_arrow.color.a = alpha;

    array.markers.push_back(
        std::move(normal_arrow));
}


void drawRobotStateFrame(
visualization_msgs::msg::MarkerArray& array,
const moveit::core::RobotState& state,
const std::string link_name,
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    const std::string& ns,
    int& id,
    double length,
    double alpha

){
    const Eigen::Isometry3d act_pose = state.getGlobalLinkTransform(link_name);
    drawFrame(array,act_pose,frame_id,stamp,ns,id, length,alpha);

}
void makeLabel(
    visualization_msgs::msg::MarkerArray& array,
    const Eigen::Vector3d& position,
    const std::string& text,
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    const std::string& ns,
    int& id)
{
    visualization_msgs::msg::Marker label;

    label.header.frame_id = frame_id;
    label.header.stamp = stamp;

    label.ns = ns;
    label.id = id++;

    label.type =
        visualization_msgs::msg::Marker::TEXT_VIEW_FACING;

    label.action =
        visualization_msgs::msg::Marker::ADD;

    label.pose.position =
        toPoint(
            position +
            Eigen::Vector3d(
                0.0,
                0.0,
                0.025));

    label.pose.orientation.w = 1.0;

    label.scale.z = 0.018;

    label.color.r = 1.0;
    label.color.g = 1.0;
    label.color.b = 1.0;
    label.color.a = 1.0;

    label.text = text;

    array.markers.push_back(
        std::move(label));
}

} // namespace
visualization_msgs::msg::MarkerArray
CutProfileServer::makeVisualization(
    const motion::CutPlan& plan,
    const std::string& frame_id) const
{
    visualization_msgs::msg::MarkerArray array;

    const auto stamp = now();

    /*
     * Clear previous visualization.
     */
    visualization_msgs::msg::Marker clear;

    clear.action =
        visualization_msgs::msg::Marker::DELETEALL;

    array.markers.push_back(clear);


    int id = 0;


    for (const auto& segment : plan.segments)
    {
        /*
         * --------------------------------------------------
         * Actual requested cut line
         * --------------------------------------------------
         *
         * Use the process poses rather than CutPathPoint here.
         * These already include standoff.
         */
        visualization_msgs::msg::Marker cut_line;

        cut_line.header.frame_id = frame_id;
        cut_line.header.stamp = stamp;

        cut_line.ns = "cut_segments";
        cut_line.id = id++;

        cut_line.type =
            visualization_msgs::msg::Marker::LINE_LIST;

        cut_line.action =
            visualization_msgs::msg::Marker::ADD;

        cut_line.scale.x = 0.005;

        cut_line.points.push_back(
            toPoint(
                segment.start_pose.translation()));

        cut_line.points.push_back(
            toPoint(
                segment.end_pose.translation()));

        // Cyan
        cut_line.color.r = 0.0;
        cut_line.color.g = 1.0;
        cut_line.color.b = 1.0;
        cut_line.color.a = 1.0;

        array.markers.push_back(
            std::move(cut_line));


        /*
         * --------------------------------------------------
         * Approach -> start
         * --------------------------------------------------
         *
         * Thin line so we can see the intended approach
         * direction as well.
         */
        visualization_msgs::msg::Marker approach_line;

        approach_line.header.frame_id = frame_id;
        approach_line.header.stamp = stamp;

        approach_line.ns = "approach_paths";
        approach_line.id = id++;

        approach_line.type =
            visualization_msgs::msg::Marker::LINE_LIST;

        approach_line.action =
            visualization_msgs::msg::Marker::ADD;

        approach_line.scale.x = 0.002;

        approach_line.points.push_back(
            toPoint(
                segment.approach_pose.translation()));

        approach_line.points.push_back(
            toPoint(
                segment.start_pose.translation()));

        approach_line.color.r = 1.0;
        approach_line.color.g = 1.0;
        approach_line.color.b = 1.0;
        approach_line.color.a = 0.6;

        array.markers.push_back(
            std::move(approach_line));


        /*
         * --------------------------------------------------
         * End -> retract
         * --------------------------------------------------
         */
        visualization_msgs::msg::Marker retract_line;

        retract_line.header.frame_id = frame_id;
        retract_line.header.stamp = stamp;

        retract_line.ns = "retract_paths";
        retract_line.id = id++;

        retract_line.type =
            visualization_msgs::msg::Marker::LINE_LIST;

        retract_line.action =
            visualization_msgs::msg::Marker::ADD;

        retract_line.scale.x = 0.002;

        retract_line.points.push_back(
            toPoint(
                segment.end_pose.translation()));

        retract_line.points.push_back(
            toPoint(
                segment.retract_pose.translation()));

        retract_line.color.r = 1.0;
        retract_line.color.g = 1.0;
        retract_line.color.b = 1.0;
        retract_line.color.a = 0.6;

        array.markers.push_back(
            std::move(retract_line));


        /*
         * --------------------------------------------------
         * Nominal tool frames
         * --------------------------------------------------
         */

        const std::string base_ns =
            "cut_pose_" + segment.name;

        drawFrame(
            array,
            segment.approach_pose,
            frame_id,
            stamp,
            base_ns + "_approach",
            id,0.04,0.35);

        drawFrame(
            array,
            segment.start_pose,
            frame_id,
            stamp,
            base_ns + "_start",
            id,0.04,0.35);

        drawFrame(
            array,
            segment.end_pose,
            frame_id,
            stamp,
            base_ns + "_end",
            id,0.04,0.35);

        drawFrame(
            array,
            segment.retract_pose,
            frame_id,
            stamp,
            base_ns + "_retract",
            id,0.04,0.35);

        if (segment.start_state){
            drawRobotStateFrame(array, *segment.start_state,plasma_link_,frame_id,stamp,base_ns+"_start",id,0.02,1.0);
        }
        if (segment.approach_state){
            drawRobotStateFrame(array, *segment.approach_state,plasma_link_,frame_id,stamp,base_ns+"_appr",id,0.02,1.0);
        }
        if (segment.end_state){
            drawRobotStateFrame(array, *segment.end_state,plasma_link_,frame_id,stamp,base_ns+"_end",id,0.02,1.0);
        }
        if (segment.retract_state){
            drawRobotStateFrame(array, *segment.retract_state,plasma_link_,frame_id,stamp,base_ns+"_retr",id,0.02,1.0);
        }
        /*
         * --------------------------------------------------
         * Labels
         * --------------------------------------------------
         */

        makeLabel(
            array,
            segment.approach_pose.translation(),
            segment.name + " approach",
            frame_id,
            stamp,
            base_ns + "_labels",
            id);

        makeLabel(
            array,
            segment.start_pose.translation(),
            segment.name + " start",
            frame_id,
            stamp,
            base_ns + "_labels",
            id);

        makeLabel(
            array,
            segment.end_pose.translation(),
            segment.name + " end",
            frame_id,
            stamp,
            base_ns + "_labels",
            id);

        makeLabel(
            array,
            segment.retract_pose.translation(),
            segment.name + " retract",
            frame_id,
            stamp,
            base_ns + "_labels",
            id);
    }


    return array;
}


void
CutProfileServer::publishVisualization(
    const motion::CutPlan& plan,
    const std::string& frame_id)
{
    visualization_pub_->publish(
        makeVisualization(
            plan,
            frame_id));
}

void CutProfileServer::publishCollisionDebug(
    const motion::CollisionDebugEvent& event)
{
    using Marker = visualization_msgs::msg::Marker;

    visualization_msgs::msg::MarkerArray array;

    const auto stamp = now();
    const std::string frame_id = move_group_->getPlanningFrame();

    // Separate namespace for each sample/iteration.
    // This preserves the history of the correction steps in RViz.
    const std::string ns =
        "sample_" + std::to_string(event.sample) +
        "_iter_" + std::to_string(event.iter);

    int id = 0;

    // -------------------------------------------------------
    // 1. Nominal TCP frame
    // -------------------------------------------------------

    drawFrame(
        array,
        event.nominal_tcp_pose,
        frame_id,
        stamp,
        ns + "_nominal_tcp",
        id,
        0.045,
        0.35);

    // -------------------------------------------------------
    // 2. Proposed TCP frame
    // -------------------------------------------------------

    const Eigen::Isometry3d actual_tcp =
        event.state.getGlobalLinkTransform(plasma_link_);

    drawFrame(
        array,
        actual_tcp,
        frame_id,
        stamp,
        ns + "_actual_tcp",
        id,
        0.035,
        1.0);

    // -------------------------------------------------------
    // 3. TCP displacement from nominal
    // -------------------------------------------------------

    const Eigen::Vector3d nominal_pos =
        event.nominal_tcp_pose.translation();

    const Eigen::Vector3d actual_pos =
        actual_tcp.translation();

    const Eigen::Vector3d tcp_delta =
        actual_pos - nominal_pos;

    if (tcp_delta.norm() > 1e-6)
    {
        auto arrow = makeArrow(
            frame_id,
            stamp,
            ns + "_tcp_displacement",
            id++,
            nominal_pos,
            tcp_delta,
            tcp_delta.norm());

        arrow.color.r = 0.0;
        arrow.color.g = 1.0;
        arrow.color.b = 0.2;
        arrow.color.a = 1.0;

        array.markers.push_back(std::move(arrow));
    }

    // -------------------------------------------------------
    // 4. Collision contacts
    // -------------------------------------------------------

    for (const auto& contact : event.contacts)
    {
        // Contact point sphere
        Marker sphere;

        sphere.header.frame_id = frame_id;
        sphere.header.stamp = stamp;

        sphere.ns = ns + "_contacts";
        sphere.id = id++;

        sphere.type = Marker::SPHERE;
        sphere.action = Marker::ADD;

        sphere.pose.position = toPoint(contact.pos_world);
        sphere.pose.orientation.w = 1.0;

        sphere.scale.x = 0.0015;
        sphere.scale.y = 0.0015;
        sphere.scale.z = 0.0015;

        sphere.color.r = 1.0;
        sphere.color.g = 0.0;
        sphere.color.b = 0.0;
        sphere.color.a = 0.9;

        array.markers.push_back(std::move(sphere));

        // Contact separation normal
        if (contact.normal_world.norm() > 1e-8)
        {
            auto arrow = makeArrow(
                frame_id,
                stamp,
                ns + "_contact_normals",
                id++,
                contact.pos_world,
                contact.normal_world,
                0.03);

            arrow.color.r = 1.0;
            arrow.color.g = 0.5;
            arrow.color.b = 0.0;
            arrow.color.a = 1.0;

            array.markers.push_back(std::move(arrow));
        }

        // Label the colliding link and penetration depth
        std::ostringstream ss;

        ss << contact.robot_link
           << " "
           << std::fixed
           << std::setprecision(1)
           << (1000.0 * contact.depth)
           << " mm";

        makeLabel(
            array,
            contact.pos_world,
            ss.str(),
            frame_id,
            stamp,
            ns + "_contact_labels",
            id);
    }

    // -------------------------------------------------------
    // 5. Iteration/status label
    // -------------------------------------------------------

    std::ostringstream status;

    status
        << event.label
        << " | sample " << event.sample
        << " | iter " << event.iter
        << " | " << event.strategy
        << " | contacts " << event.contacts.size()
        << " | TCP offset "
        << std::fixed << std::setprecision(2)
        << (1000.0 * tcp_delta.norm())
        << " mm";

    makeLabel(
        array,
        actual_pos,
        status.str(),
        frame_id,
        stamp,
        ns + "_status",
        id);

    // -------------------------------------------------------
    // 6. Publish markers and proposed robot state
    // -------------------------------------------------------

    collision_debug_pub_->publish(array);

    publishDebugRobot(event.state);
}
    
    void CutProfileServer::publishDebugRobot(
    const moveit::core::RobotState& state)
{
    moveit_msgs::msg::DisplayRobotState msg;

    moveit::core::robotStateToRobotStateMsg(
        state, msg.state);

    msg.highlight_links.clear();

    debug_robot_pub_->publish(msg);
}

void CutProfileServer::handleApproval(const std::shared_ptr<hb_robot_interfaces::srv::ApproveMotion::Request> request,
        std::shared_ptr<hb_robot_interfaces::srv::ApproveMotion::Response>response){
           std::string operation; 
            {
                std::lock_guard<std::mutex> lock(approval_mutex_);

                    if (!approval_pending_ ||
                        motion_approved_ ||
                        motion_rejected_) {
                        response->accepted = false;
                        response->message =
                            "No pending motion approval";
                        return;
                    }


                    operation = approval_operation_;       
                    motion_approved_ = request->approve;
                    motion_rejected_ = !request->approve;
        }
            approval_cv_.notify_all();

            response->accepted = true;

            // Legacy service field is bool, not text. Keep its acknowledgement
            // semantics; the operation/feedback carries the readable interval.
            response->message = true;
            RCLCPP_INFO(get_logger(), "[CUT APPROVAL REPLY] approve=%d operation=%s",
                int(request->approve), operation.c_str());

        }




void CutProfileServer::handleTorchFault(
    const std::shared_ptr<
        hb_robot_interfaces::srv::ClearTorchFault::Request> request,
    std::shared_ptr<
        hb_robot_interfaces::srv::ClearTorchFault::Response> response)
{
    response->success = false;

    if (!request->operator_approved) {
        response->message = "Operator approval required";
        return;
    }

    if (busy_.load() ||
        motion_active_.load() ||
        retreat_active_.load() ||
        escape_busy_.load()) {
        response->message =
            "Cutting, recovery, or another action is active";
        return;
    }

    if (!torch_controller_) {
        response->message = "Torch controller unavailable";
        return;
    }

    // Do not permit a fault reset while an execution worker
    // owns the motion path.
    std::unique_lock<std::mutex> execution_lock(
        execution_mutex_, std::try_to_lock);

    if (!execution_lock.owns_lock()) {
        response->message =
            "Execution worker has not finished";
        return;
    }

    // Recheck after acquiring the execution lock.
    if (busy_.load() ||
        motion_active_.load() ||
        retreat_active_.load() ||
        escape_busy_.load()) {
        response->message = "Execution state changed";
        return;
    }

    const auto task = taskStateFreshness();

    if (!task.fresh ||
        !task.state.supervision_valid ||
        !task.state.imu_stable ||
        !task.state.workpiece_pose_valid ||
        task.state.motion_fault_active) {
        response->message =
            "Fresh, stable TaskState and valid pose required";
        return;
    }

    if (!torch_controller_->hasFreshIO()) {
        response->message = "Torch I/O stale";
        return;
    }

    const auto telemetry = torch_controller_->snapshot();

    if (telemetry.output_on != std::optional<bool>(false) ||
        telemetry.transfer_detected != std::optional<bool>(false)) {
        response->message =
            "Torch OFF and transfer absent must be confirmed";
        return;
    }

    if (!torch_controller_->clearFault()) {
        response->message =
            "Torch fault could not be cleared";
        return;
    }

    // Only the local torch controller is cleared here.
    // TaskStateServer owns its own latched process fault.
    response->success = true;
    response->message =
        "Torch controller fault cleared; "
        "clear TaskState process latch separately";

    RCLCPP_WARN(
        get_logger(),
        "[TORCH CLEAR] Local fault cleared by operator request");
}

    /////////////////////// RECOVERY GOALL HANDLING //////////////////////////
   
    rclcpp_action::GoalResponse
        CutProfileServer::handleRecoveryGoal(
            const rclcpp_action::GoalUUID&,
            std::shared_ptr<const RecoverCut::Goal> goal)
        {
            if (goal->interrupted_plan_id.empty() ||
                goal->cut_id.empty() ||
                escape_busy_.load())
                return rclcpp_action::GoalResponse::REJECT;

            bool idle = false;

            if (!busy_.compare_exchange_strong(idle, true))
                return rclcpp_action::GoalResponse::REJECT;

            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        }

    rclcpp_action::CancelResponse
CutProfileServer::handleRecoveryCancel(
    const std::shared_ptr<GoalHandleRecoverCut>)
{
    requestRecoveryStop();
    return rclcpp_action::CancelResponse::ACCEPT;
}

    void CutProfileServer::handleRecoveryAccepted(
        const std::shared_ptr<GoalHandleRecoverCut> goal)
    { startRecoveryWorker(goal,false); }

    void CutProfileServer::startRecoveryWorker(
        const std::shared_ptr<GoalHandleRecoverCut> goal,bool saved_home_only)
    {
        if (recovery_worker_.joinable())
            recovery_worker_.join();

        recovery_worker_ = std::thread(
            [this, goal, saved_home_only] {
                try {
                    recoverCut(goal,saved_home_only);
                } catch (const std::exception& e) {
                    requestRecoveryStop();
                    auto result =
                        std::make_shared<RecoverCut::Result>();

                    result->success = false;
                    result->interrupted = true;
                    result->pose_revalidation_required = !taskStateFreshness().state.workpiece_pose_valid;
                    result->message = e.what();

                    releaseGoalAdmission();

                    if (goal->is_canceling())
                        goal->canceled(result);
                    else
                        goal->abort(result);
                }
            });
    }


       
CutProfileServer::MotionOutcome
CutProfileServer::waitForRecoveryApproval(
    const std::shared_ptr<GoalHandleRecoverCut>& goal)
{
    while (rclcpp::ok()) {
        if (goal->is_canceling())
            return MotionOutcome::CANCELED;

        if (escape_busy_.load() || !recoveryHardwareReady())
            return MotionOutcome::FAILED;

        const auto task = taskStateFreshness();

        if (!task.fresh ||
            !hb_robot::recovery::geometryPermitted(task.state) ||
            !task.state.scene_valid ||
            !hb_robot::recovery::sameVersions(
                task.state, execution_state_) ||
            task.state.scene_id != execution_state_.scene_id ||
            task.state.cut_environment_id != execution_state_.cut_environment_id ||
            !torch_controller_ ||
            !torch_controller_->hasFreshIO() ||
            torch_controller_->hasFault())
            return MotionOutcome::FAILED;

        const auto t = torch_controller_->snapshot();

        if (t.output_on != std::optional<bool>(false) ||
            t.transfer_detected != std::optional<bool>(false))
            return MotionOutcome::FAILED;

        std::unique_lock<std::mutex> lock(approval_mutex_);

        if (motion_rejected_)
            return MotionOutcome::REJECTED;

        if (motion_approved_)
            return MotionOutcome::SUCCESS;

        approval_cv_.wait_for(
            lock, std::chrono::milliseconds(100));
    }

    return MotionOutcome::FAILED;
}

void CutProfileServer::requestRecoveryStop()
{
    latchMotionStop("requestRecoveryStop");

    if (torch_controller_)
        torch_controller_->requestOutputOff();

    if (move_group_ &&
        (motion_active_.load() ||
         recovery_motion_active_.load()))
        move_group_->stop();

    approval_cv_.notify_all();
}


    
    CutProfileServer::MotionOutcome
    CutProfileServer::executeRecoveryMotion(
            const moveit::planning_interface::MoveGroupInterface::Plan& plan,
            const std::shared_ptr<GoalHandleRecoverCut>& goal,
            const std::string& phase)
        {
            if (goal->is_canceling())
                return MotionOutcome::CANCELED;

            const auto safe = [&]() {
                const auto task = taskStateFreshness();

                if (!recoveryHardwareReady() || !task.fresh ||
                    !hb_robot::recovery::geometryPermitted(task.state) ||
                    !task.state.scene_valid ||
                    !hb_robot::recovery::sameVersions(
                        task.state, execution_state_) ||
                    task.state.scene_id != execution_state_.scene_id ||
                    task.state.cut_environment_id != execution_state_.cut_environment_id ||
                    !torch_controller_ ||
                    !torch_controller_->hasFreshIO() ||
                    torch_controller_->hasFault())
                    return false;

                const auto t = torch_controller_->snapshot();

                return t.output_on == std::optional<bool>(false) &&
                    t.transfer_detected == std::optional<bool>(false);
            };

            if (cut_stop_requested_.load() || !safe())
                return MotionOutcome::FAILED;

            auto feedback = std::make_shared<RecoverCut::Feedback>();
            feedback->stage = phase;
            goal->publish_feedback(feedback);

            // A stationary recovery leg is a checked hold, not a controller goal
            // with a degenerate time parameterization.
            if(plan.trajectory_.joint_trajectory.points.size()==1) {
                const auto began=std::chrono::steady_clock::now();
                // Controller SUCCESS can precede the existing 300 ms quiet
                // confirmation. Wait within the existing 3 s recovery budget.
                while(!robotStationaryConfirmed(std::chrono::milliseconds(300))) {
                    if(goal->is_canceling()) return MotionOutcome::CANCELED;
                    if(cut_stop_requested_.load() || !safe()) {
                        RCLCPP_ERROR(get_logger(),"[RECOVERY HOLD] phase=%s predicate=authorization_or_stop",phase.c_str());
                        return MotionOutcome::FAILED;
                    }
                    if(std::chrono::steady_clock::now()-began>=std::chrono::seconds(3)) {
                        RCLCPP_ERROR(get_logger(),"[RECOVERY HOLD] phase=%s predicate=stationary_confirmation_timeout wait_limit_ms=3000 quiet_required_ms=300",phase.c_str());
                        return MotionOutcome::FAILED;
                    }
                    std::unique_lock<std::mutex> lock(robot_stationary_mutex_);
                    robot_stationary_cv_.wait_for(lock,std::chrono::milliseconds(20));
                }
                const auto actual=move_group_->getCurrentState(1.0);
                const auto target=getFinalState(plan);
                if(!actual || actual->distance(target,actual->getJointModelGroup(planning_group_))>0.005 ||
                    !robotStationaryConfirmed(std::chrono::milliseconds(300)) || !safe() || cut_stop_requested_ || goal->is_canceling()) {
                    RCLCPP_ERROR(get_logger(),"[RECOVERY HOLD] phase=%s predicate=measured_pose_or_final_guard",phase.c_str());
                    return MotionOutcome::FAILED;
                }
                RCLCPP_INFO(get_logger(),"[RECOVERY HOLD] phase=%s predicate=confirmed elapsed_ms=%.1f quiet_required_ms=300 controller_goal=none",
                    phase.c_str(),std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count());
                return MotionOutcome::SUCCESS;
            }

            const auto outcome = move_group_->execute(plan);

            if (goal->is_canceling())
                return MotionOutcome::CANCELED;

            if (cut_stop_requested_.load() ||
                !safe() ||
                outcome != moveit::core::MoveItErrorCode::SUCCESS)
                return MotionOutcome::FAILED;

            return MotionOutcome::SUCCESS;
        }

                    namespace {

                    using RecoveryPlan =
                        moveit::planning_interface::MoveGroupInterface::Plan;

                    bool recoveryJointMatch(
                        const moveit::core::RobotState& actual,
                        const moveit::core::RobotState& target,
                        const moveit::core::JointModelGroup* jmg,
                        double tolerance_rad = 0.02)
                    {
                        if (!jmg) return false;

                        std::vector<double> a, b;
                        actual.copyJointGroupPositions(jmg, a);
                        target.copyJointGroupPositions(jmg, b);

                        if (a.size() != b.size() || a.empty())
                            return false;

                        for (size_t i = 0; i < a.size(); ++i) {
                            if (!std::isfinite(a[i]) ||
                                !std::isfinite(b[i]) ||
                                std::abs(a[i] - b[i]) > tolerance_rad)
                                return false;
                        }
                        return true;
                    }

                    bool recoveryPathValid(
                        const RecoveryPlan& plan,
                        const planning_scene::PlanningSceneConstPtr& scene,
                        const std::string& group)
                    {
                        std::string failure;
                        const bool valid=motion::checkedJointPath(plan.trajectory_,scene,group,failure);
                        if(!valid) RCLCPP_WARN(rclcpp::get_logger("cut_profile_server"),
                            "[CUT RECOVERY PATH REJECT] predicate=%s",failure.c_str());
                        return valid;
                    }

                    } // anonymous namespace


bool CutProfileServer::recoveryRobotStationary(
    const moveit::core::JointModelGroup* jmg)
{
    return jmg && waitForRobotStationary(
        std::chrono::milliseconds(3000), std::chrono::milliseconds(300));
}

bool CutProfileServer::armApprovedRecoveryMotion(
    uint64_t expected_generation,
    const std::shared_ptr<GoalHandleRecoverCut>& goal)
{
    std::lock_guard<std::mutex> lock(stop_mutex_);

    if (stop_generation_.load() != expected_generation ||
        goal->is_canceling() ||
        escape_busy_.load() ||
        !busy_.load() ||
        recovery_motion_active_.load()) {
        return false;
    }

    const auto task = taskStateFreshness();

    if (!recoveryHardwareReady() || !task.fresh ||
        !hb_robot::recovery::geometryPermitted(task.state) ||
        !task.state.scene_valid ||
        !hb_robot::recovery::sameVersions(
            task.state, execution_state_) ||
        task.state.scene_id != execution_state_.scene_id ||
        task.state.cut_environment_id != execution_state_.cut_environment_id ||
        !torch_controller_ ||
        !torch_controller_->hasFreshIO() ||
        torch_controller_->hasFault()) {
        return false;
    }

    const auto telemetry = torch_controller_->snapshot();

    if (telemetry.output_on != std::optional<bool>(false) ||
        telemetry.transfer_detected != std::optional<bool>(false)) {
        return false;
    }

    // Recheck the same feedback window immediately before recovery is armed.
    if (!robotStationaryConfirmed(std::chrono::milliseconds(300)))
        return false;

    // Clear only the previous interruption's stop latch.
    // New stop requests must acquire stop_mutex_.
    cut_stop_requested_.store(false);
    recovery_motion_active_.store(true);
    motion_active_.store(true);

    return true;
}

void CutProfileServer::finishRecoveryMotion()
{
    // Call only after MoveIt execution is terminal.
    std::lock_guard<std::mutex> lock(stop_mutex_);
    recovery_motion_active_.store(false);
    motion_active_.store(false);
}
                
    void CutProfileServer::recoverCut(
        const std::shared_ptr<GoalHandleRecoverCut> goal,bool saved_home_only)
            {
                using Clock = std::chrono::steady_clock;

                auto result =
                    std::make_shared<RecoverCut::Result>();


                    result->success = false;
                    result->home_reached = false;
                    result->station_reached = false;
                    result->interrupted = true;

                result->pose_revalidation_required = !taskStateFreshness().state.workpiece_pose_valid;

                auto fail = [&](const std::string& message) {
                    

                    result->success = false;
                    result->home_reached = false;
                    result->station_reached = false;
                    result->interrupted = true;
                    result->message = message;
                    result->pose_revalidation_required = !taskStateFreshness().state.workpiece_pose_valid;

                    releaseGoalAdmission();

                    if (goal->is_canceling())
                        goal->canceled(result);
                    else
                        goal->abort(result);
                };

                // Do not wait indefinitely behind an active cut.
                std::unique_lock<std::mutex> execution_lock(
                    execution_mutex_, std::try_to_lock);

                if (!execution_lock.owns_lock()) {
                    fail("Execution worker still active");
                    return;
                }

                const auto request = goal->get_goal();

                const auto it =
                    stored_plans_.find(request->interrupted_plan_id);

                if (it == stored_plans_.end()) {
                    fail("Interrupted stored plan not found");
                    return;
                }

                auto& stored = it->second;

                if (stored.cut_id != request->cut_id ||
                    (!saved_home_only && !stored.consumed && !stored.localization_started) ||
                    stored.executable.cuts.size() != 1) {
                    fail("Invalid interrupted feature plan");
                    return;
                }

                if (!torch_controller_ ||
                    !torch_controller_->hasFreshIO()) {
                    fail("Torch telemetry unavailable");
                    return;
                }

                const auto telemetry =
                    torch_controller_->snapshot();

                if (telemetry.output_on !=
                        std::optional<bool>(false) ||
                    telemetry.transfer_detected !=
                        std::optional<bool>(false) ||
                    torch_controller_->hasFault()) {
                    fail("Torch is not confirmed safe for recovery");
                    return;
                }

                if (!recoveryHardwareReady()) {
                    fail("Recovery requires fresh torch OFF and referenced height HOME (position=0, switch active, tracking off)");
                    return;
                }
                const uint64_t recovery_stop_generation = stop_generation_.load();
                const auto task = taskStateFreshness();

                if (!task.fresh ||
                    !hb_robot::recovery::geometryPermitted(
                        task.state) ||
                    !hb_robot::recovery::sameVersions(
                        task.state, stored.versions) ||
                    task.state.scene_id != stored.versions.scene_id ||
                    task.state.cut_environment_id != stored.versions.cut_environment_id ||
                    !task.state.scene_valid) {
                    fail("TaskState is not valid for recovery");
                    return;
                }

                

                // Continue with flap opening, stationary-state checks,
                // fresh scene validation and recovery planning.

                ////
                const auto& cut =
                    stored.executable.cuts.front();

                const auto retract_goal =
                    getFinalState(cut.process.retract);

                /// recover to home:


                if (!waitForRobotStationary(std::chrono::milliseconds(3000),
                                            std::chrono::milliseconds(300))) {
                    fail("Robot not confirmed stationary before recovery planning");
                    return;
                }

                auto actual = move_group_->getCurrentState(2.0);

                if (!actual) {
                    fail("Cannot obtain actual robot state");
                    return;
                }

                actual->update();

                // Construct inspection_home from the SRDF,
                // as already done in your planning code.
                moveit::core::RobotState home(
                    move_group_->getRobotModel());

                home.setToDefaultValues();

                const auto* jmg =
                    home.getJointModelGroup(planning_group_);

                if (!jmg) {
                    fail("Planning group unavailable");
                    return;
                }

                const auto& names = jmg->getDefaultStateNames();

                if (std::find(
                        names.begin(),
                        names.end(),
                        inspection_home_state_) == names.end()) {
                    fail("SRDF home state is missing: " + inspection_home_state_);
                    return;
                }

                home.setToDefaultValues(
                    jmg, inspection_home_state_);

                home.update();
                const bool recover_to_station=bool(stored.station) && !saved_home_only;
                const bool reuse_cut_exit=stored.consumed && recover_to_station && cutContextReady(stored.local_context);
                // A failed acquisition/adaptation has a station even without a
                // committed correction. Copy identity before clearing stale fits.
                const auto destination_context=cutContextReady(stored.local_context) ? stored.local_context :
                    (stored.station ? stored.station->context : CutLocalContext{});
                if(saved_home_only && stored.station &&
                    (destination_context.cut_id!=stored.cut_id || destination_context.feature_id!=cut.name ||
                     destination_context.context_id.empty() ||
                     !hb_robot::recovery::sameVersions(destination_context.baseline,stored.versions) ||
                     destination_context.baseline.cut_environment_id!=stored.versions.cut_environment_id)) {
                    fail("Saved home route context does not match the selected feature/geometry");return;
                }
                auto destination=home;
                const std::string destination_name=recover_to_station ? "saved_inspection_station" : inspection_home_state_;
                if(recover_to_station) {
                    const auto& context=destination_context;
                    const auto& joints=context.station;
                    if(context.cut_id!=stored.cut_id || context.feature_id!=cut.name ||
                        context.context_id.empty() || joints.name.size()!=joints.position.size() || joints.name.empty()) {
                        fail("Recovery station identity/joints invalid");return;
                    }
                    for(const auto& name:jmg->getVariableNames()) {
                        const auto found=std::find(joints.name.begin(),joints.name.end(),name);
                        if(found==joints.name.end()) {fail("Recovery station missing joint="+name);return;}
                        const double q=joints.position[std::distance(joints.name.begin(),found)];
                        if(!std::isfinite(q)) {fail("Recovery station has nonfinite joint="+name);return;}
                        destination.setVariablePosition(name,q);
                    }
                    destination.update();
                    if(reuse_cut_exit && !cut.transit_out) {fail("Saved corrected retract-to-station route missing");return;}
                }

                std::optional<
                    moveit::planning_interface::
                        MoveGroupInterface::Plan> to_retract;

                std::optional<
                    moveit::planning_interface::
                        MoveGroupInterface::Plan> to_destination;
                std::optional<CutRelocalizer::Plan> saved_home_baseline_check;

                planning_scene::PlanningScenePtr recovery_parent;
                {
                    if(!planning_scene_monitor_->requestPlanningSceneState("/get_planning_scene")) {
                        fail("Cannot refresh recovery parent scene");return;
                    }
                    planning_scene_monitor::LockedPlanningSceneRO locked(planning_scene_monitor_);
                    recovery_parent=localCutScene(locked->diff(),CutLocalContext{});
                }
                const auto recovery_scene=localCutScene(recovery_parent,stored.local_context);
                const auto local_canceled=[&] {
                    TaskState live;
                    return goal->is_canceling() || escape_busy_.load() ||
                        stop_generation_.load()!=recovery_stop_generation || !taskPermitsExecution(&live) ||
                        !hb_robot::recovery::sameVersions(live,stored.versions) ||
                        live.scene_id!=stored.versions.scene_id || live.cut_environment_id!=stored.versions.cut_environment_id ||
                        !recoveryHardwareReady();
                };
                const auto recovery_transit=[&](const auto& from,const auto& to) -> std::optional<CutRelocalizer::Plan> {
                    if(!stored.station) return planToState(from,to);
                    try {return relocalizer_->transit(from,to,recovery_scene,local_canceled);}
                    catch(const std::exception& error) {RCLCPP_ERROR(get_logger(),"[LOCAL RECOVERY] %s",error.what());return {};}
                };



                const bool already_at_station=recover_to_station && actual->distance(destination,jmg)<0.005;
                if(saved_home_only) {
                    // Deferral must finish at the configured global home before
                    // selecting another feature. No planner fallback is allowed.
                    std::vector<std::pair<std::string,CutRelocalizer::Plan>> routes;
                    const auto hold=[&](const auto& state) {
                        CutRelocalizer::Plan p;moveit::core::robotStateToRobotStateMsg(state,p.start_state_);
                        auto& jt=p.trajectory_.joint_trajectory;jt.joint_names=jmg->getVariableNames();
                        trajectory_msgs::msg::JointTrajectoryPoint point;state.copyJointGroupPositions(jmg,point.positions);
                        point.velocities.assign(point.positions.size(),0);point.accelerations=point.velocities;
                        jt.points={point};return p;
                    };
                    routes.emplace_back("already_at_home",hold(home));
                    const auto append=[&](const std::string& name,const auto& path) {routes.emplace_back(name,path);};
                    if(stored.station) {
                        CutRelocalizer::Plan home_leg;home_leg.start_state_=destination_context.home_start;
                        home_leg.trajectory_=destination_context.home_trajectory;
                        append("saved_station_to_home",home_leg);
                        if(cut.transit_out && cutContextReady(stored.local_context)) {
                            try {
                                const auto exit=motion::joinResidualPlans(*cut.transit_out,home_leg);
                                append("saved_retract_station_home",exit);
                                append("saved_retract_motion_station_home",motion::joinResidualPlans(cut.process.retract,exit));
                            } catch(const std::exception& e) {RCLCPP_WARN(get_logger(),"[DEFER HOME ROUTE] suffix_join_rejected=%s",e.what());}
                        }
                        try {
                            auto back=stored.station->to_station;
                            back.trajectory_=motion::reverseStoppedTrajectory(back.trajectory_);
                            auto start=getFinalState(stored.station->to_station);
                            moveit::core::robotStateToRobotStateMsg(start,back.start_state_);
                            append("saved_station_entry_reversed",back);
                        } catch(const std::exception& e) {RCLCPP_WARN(get_logger(),"[DEFER HOME ROUTE] reverse_rejected=%s",e.what());}
                    } else if(cut.transit_out) append("saved_cut_return_home",*cut.transit_out);
                    for(const auto& candidate:routes) {
                        const auto suffix=motion::savedReturnSuffix(candidate.second,*actual,home,jmg);
                        if(!suffix) continue;
                        auto timed=motion::retimeTransitTrajectory(*suffix,move_group_->getRobotModel(),planning_group_,plasma_link_,
                            transit_velocity_scaling_,transit_acceleration_scaling_);
                        if(candidate.first=="saved_retract_motion_station_home") {
                            // Only the home/station transit is accelerated. If
                            // recovery starts on the controlled retract, retain
                            // that prefix's process speed and stopped join.
                            const auto retract_end=getFinalState(cut.process.retract);
                            if(auto prefix=motion::savedReturnSuffix(cut.process.retract,*actual,retract_end,jmg)) {
                                CutRelocalizer::Plan home_leg;home_leg.start_state_=destination_context.home_start;
                                home_leg.trajectory_=destination_context.home_trajectory;
                                const auto transit=motion::joinResidualPlans(*cut.transit_out,home_leg);
                                timed=motion::joinResidualPlans(motion::retimeResidualTrajectory(*prefix,
                                    move_group_->getRobotModel(),planning_group_,plasma_link_,cut.parameters.retract_vel_m_s,
                                    transit_velocity_scaling_,transit_acceleration_scaling_),
                                    motion::retimeTransitTrajectory(transit,move_group_->getRobotModel(),planning_group_,plasma_link_,
                                        transit_velocity_scaling_,transit_acceleration_scaling_));
                            }
                        }
                        RCLCPP_INFO(get_logger(),"[DEFER HOME TIMING] source=%s parent_s=%.3f transit_s=%.3f velocity_scaling=%.3f acceleration_scaling=%.3f geometry=retained timing=joint_transit_limits",
                            candidate.first.c_str(),rclcpp::Duration(suffix->trajectory_.joint_trajectory.points.back().time_from_start).seconds(),
                            rclcpp::Duration(timed.trajectory_.joint_trajectory.points.back().time_from_start).seconds(),
                            transit_velocity_scaling_,transit_acceleration_scaling_);
                        std::string why;
                        auto nominal_guard=timed;
                        if(stored.station && candidate.first.find("saved_retract")==0) {
                            CutRelocalizer::Plan home_leg;home_leg.start_state_=destination_context.home_start;
                            home_leg.trajectory_=destination_context.home_trajectory;
                            // As in ordinary corrected-cut recovery, validate the
                            // corrected exit locally and nominal station/home
                            // legs conservatively, without mixing both meshes.
                            nominal_guard=motion::joinResidualPlans(stored.station->exit_to_station,home_leg);
                        }
                        if(!motion::checkedJointPath(timed.trajectory_,recovery_scene,planning_group_,why) ||
                            (stored.station && !relocalizer_->transitPathValid(nominal_guard,recovery_parent,stored.local_context,true))) {
                            RCLCPP_WARN(get_logger(),"[DEFER HOME ROUTE] source=%s predicate=%s",candidate.first.c_str(),why.c_str());continue;
                        }
                        to_retract=hold(*actual);to_destination=std::move(timed);
                        saved_home_baseline_check=std::move(nominal_guard);
                        RCLCPP_INFO(get_logger(),"[DEFER HOME ROUTE] feature=%s plan=%s source=%s home=%s points=%zu planning=none approval=required",
                            cut.name.c_str(),request->interrupted_plan_id.c_str(),candidate.first.c_str(),inspection_home_state_.c_str(),
                            to_destination->trajectory_.joint_trajectory.points.size());
                        break;
                    }
                    if(!to_destination) {
                        fail("No saved home route matches the stopped joints and current scene; no replanning performed, feature not advanced");return;
                    }
                } else if(already_at_station) {
                    // A completed return or retried recovery is already at its destination.
                    // Preserve the same approval/stop/scene gates, but submit no motion.
                    to_retract=recovery_transit(*actual,*actual);
                    if(to_retract) to_destination=recovery_transit(*actual,*actual);
                } else if(recover_to_station && !stored.consumed) {
                    // No cutting motion occurred: return directly to the exact
                    // saved station; do not visit the nominal retract or home.
                    to_retract=recovery_transit(*actual,destination);
                    if(to_retract) to_destination=recovery_transit(destination,destination);
                } else if (request->prefer_retract_endpoint) {
                    // Before a cut, the shared station is the recovery waypoint;
                    // after cutting, retain the executed plan's actual retract.
                    auto waypoint=retract_goal;
                    if(!stored.consumed && stored.station) {
                        waypoint=*actual;
                        const auto& joints=stored.station->context.station;
                        for(size_t j=0;j<joints.name.size();++j) waypoint.setVariablePosition(joints.name[j],joints.position[j]);
                        waypoint.update();
                    }
                    to_retract = recovery_transit(*actual,waypoint);

                    if (goal->is_canceling() || escape_busy_.load() ||
                        stop_generation_.load()!=recovery_stop_generation || !recoveryHardwareReady()) {
                        fail("Recovery canceled or preconditions changed during planning");
                        return;
                    }
                    if (to_retract) {
                        if(reuse_cut_exit) {
                            // This is the cut-approved corrected retract -> nominal retract
                            // -> station route. Revalidate it; do not plan it again.
                            to_destination=*cut.transit_out;
                            RCLCPP_INFO(get_logger(),"[CUT RECOVERY REUSE] feature=%s context=%s route=corrected_retract->nominal_retract->saved_station",
                                stored.local_context.feature_id.c_str(),stored.local_context.context_id.c_str());
                        } else {
                            to_destination = recovery_transit(getFinalState(*to_retract),destination);
                        }
                    }
                }
                if (goal->is_canceling() || escape_busy_.load() ||
                    stop_generation_.load()!=recovery_stop_generation || !recoveryHardwareReady()) {
                    fail("Recovery canceled or preconditions changed during planning");
                    return;
                }
                if (!setFlapClosed(false, [&] {
                        return goal->is_canceling() || escape_busy_.load() ||
                            stop_generation_.load()!=recovery_stop_generation;
                    })) {
                    fail("Could not open camera flap for recovery");
                    return;
                }

                // Do not execute anything yet.
                // Both legs must pass fresh collision and
                // trajectory-continuity validation.
               
                // Both legs must exist before asking for approval.
                if (!to_retract || !to_destination) {
                    fail("Two-leg recovery route unavailable");
                    return;
                }
           
            ///////////////////////////////////////////////////////////////


            if (!planning_scene_monitor_->requestPlanningSceneState(
                    "/get_planning_scene")) {
                fail("Cannot refresh recovery planning scene");
                return;
            }

            planning_scene::PlanningScenePtr scene;
            {
                planning_scene_monitor::LockedPlanningSceneRO locked(
                    planning_scene_monitor_);

                if (!locked) {
                    fail("Cannot lock recovery scene");
                    return;
                }

                auto copy = locked->diff();
                copy->decoupleParent();
                scene = copy;
            }
            if(cutContextReady(stored.local_context)) scene=localCutScene(scene,stored.local_context);
            if (!prepareCuttingScene(scene)) {
                    fail("Recovery scene normalization failed");
                    return;
                }

            if (!scene ||
                !scene->getWorld()->hasObject("wk_workpiece_collision") ||
                scene->getWorld()->hasObject("inspection_workpiece")) {
                fail("Recovery scene is missing authoritative workpiece");
                return;
            }

            if (!recoveryPathValid(*to_retract, scene, planning_group_) ||
                !recoveryPathValid(*to_destination, scene, planning_group_) ||
                (stored.station && !already_at_station && !relocalizer_->transitPathValid(saved_home_baseline_check ? *saved_home_baseline_check : reuse_cut_exit ? stored.station->exit_to_station : *to_destination,recovery_parent,stored.local_context,true))) {
                fail("Recovery trajectory collision/bounds validation failed");
                return;
            }

            const auto first_start =
                [&] {
                    moveit::core::RobotState s(move_group_->getRobotModel());
                    moveit::core::robotStateMsgToRobotState(
                        to_retract->start_state_, s);
                    s.update();
                    return s;
                }();

            const auto first_end = getFinalState(*to_retract);

            const auto second_start =
                [&] {
                    moveit::core::RobotState s(move_group_->getRobotModel());
                    moveit::core::robotStateMsgToRobotState(
                        to_destination->start_state_, s);
                    s.update();
                    return s;
                }();

            if (!recoveryJointMatch(*actual, first_start, jmg)) {
                fail("First recovery plan does not start at stopped robot state");
                return;
            }

            if (!recoveryJointMatch(first_end, second_start, jmg)) {
                fail("Recovery legs are not joint-continuous");
                return;
            }

            if (!recoveryJointMatch(getFinalState(*to_destination), destination, jmg)) {
                fail("Recovery plan does not terminate at "+destination_name);
                return;
            }
            
            if (!actual->satisfiesBounds(jmg) ||
                scene->isStateColliding(*actual, planning_group_)) {
                fail("Stopped robot state is invalid or colliding");
                return;
            }

            RCLCPP_INFO(
                get_logger(),
                "[CUT RECOVERY] Both recovery legs validated "
                "against synchronized scene");


            moveit_msgs::msg::DisplayTrajectory recovery_preview;
            recovery_preview.model_id=move_group_->getRobotModel()->getName();
            recovery_preview.trajectory_start=to_retract->start_state_;
            try {
                recovery_preview.trajectory={motion::spliceStoppedTrajectories(
                    to_retract->trajectory_,to_destination->trajectory_)};
            } catch(const std::exception& error) {
                // Preview splicing is stricter than the checked execution start
                // tolerance. A display layout must not invalidate the route.
                recovery_preview.trajectory={to_retract->trajectory_,to_destination->trajectory_};
                RCLCPP_WARN(get_logger(),"[CUT RECOVERY PREVIEW] separate checked legs: %s",error.what());
            }
            display_traj_pub_->publish(recovery_preview);

            auto feedback = std::make_shared<RecoverCut::Feedback>();
            feedback->stage = "awaiting recovery motion approval";
            goal->publish_feedback(feedback);

               

            execution_state_ = task.state;

            {
                std::lock_guard<std::mutex> lock(approval_mutex_);

                motion_approved_ = false;
                motion_rejected_ = false;
                approval_operation_ =
                    "recovery/" + request->interrupted_plan_id;
                approval_pending_ = true;
            }





            RCLCPP_WARN(
                get_logger(),
                "[CUT RECOVERY] Awaiting operator approval: "
                "plan=%s route=%s",
                request->interrupted_plan_id.c_str(),saved_home_only ? "saved_route_to_global_home (no replanning)" : already_at_station ? "saved_station_hold (no motion)" :
                reuse_cut_exit ? "actual->corrected_retract->nominal_retract->saved_station" :
                recover_to_station ? "actual->saved_station" : ("actual->retract->" + inspection_home_state_).c_str());
            const uint64_t stop_generation_before_approval = recovery_stop_generation;
            const auto approval = waitForRecoveryApproval(goal);

            {
                std::lock_guard<std::mutex> lock(approval_mutex_);
                approval_pending_ = false;
                approval_operation_.clear();
            }

            if (approval != MotionOutcome::SUCCESS) {
                fail("Recovery approval rejected or invalidated");
                return;
            }

            // Recheck fresh TaskState, actual start configuration,
            // torch OFF, flap clearance, scene and both trajectories
            // after approval. Approval alone must not bypass these gates.

            ///////////////////////////////////////////////////

            // Recheck after approval.
            const auto refreshed = taskStateFreshness();

            if (!recoveryHardwareReady() || !refreshed.fresh ||
                !hb_robot::recovery::geometryPermitted(refreshed.state) ||
                !refreshed.state.scene_valid ||
                !hb_robot::recovery::sameVersions(
                    refreshed.state, execution_state_) ||
                refreshed.state.scene_id != execution_state_.scene_id ||
                refreshed.state.cut_environment_id != execution_state_.cut_environment_id) {
                fail("TaskState changed after recovery approval");
                return;
            }

            if (goal->is_canceling() || escape_busy_.load()) {
                fail("Recovery canceled before execution");
                return;
            }

            // Approval may have been pending for minutes. Refresh and validate
            // BOTH legs again before arming, with the same scene normalization.
            if (!planning_scene_monitor_->requestPlanningSceneState("/get_planning_scene")) {
                fail("Cannot refresh recovery scene after approval");
                return;
            }
            {
                planning_scene_monitor::LockedPlanningSceneRO locked(planning_scene_monitor_);
                if (!locked) { fail("Cannot lock post-approval recovery scene"); return; }
                scene = locked->diff();
                scene->decoupleParent();
            }
            const auto recovery_home_parent=scene;
            if(cutContextReady(stored.local_context)) scene=localCutScene(scene,stored.local_context);
            if (!prepareCuttingScene(scene) ||
                !scene->getWorld()->hasObject("wk_workpiece_collision") ||
                scene->getWorld()->hasObject("inspection_workpiece") ||
                !recoveryPathValid(*to_retract, scene, planning_group_) ||
                !recoveryPathValid(*to_destination, scene, planning_group_) ||
                (stored.station && !already_at_station && !relocalizer_->transitPathValid(saved_home_baseline_check ? *saved_home_baseline_check : reuse_cut_exit ? stored.station->exit_to_station : *to_destination,recovery_home_parent,stored.local_context,true))) {
                fail("Recovery paths invalid after approval");
                return;
            }
            if (!recoveryRobotStationary(jmg)) {
                fail("Robot not confirmed stationary");
                return;
            }

            auto measured_start = move_group_->getCurrentState(2.0);

            if (!measured_start ||
                !recoveryJointMatch(*measured_start, first_start, jmg)) {
                fail("Recovery start state changed after approval");
                return;
            }

            // REQUIRED: synchronized recovery admission that clears
            // only the previous stop latch and cannot erase a new stop.
            // Do not replace this with an unconditional store(false).
            if (!armApprovedRecoveryMotion(
                    stop_generation_before_approval, goal)) {
                fail("Recovery motion admission denied");
                return;
            }

            RCLCPP_WARN(
                get_logger(),
                "[CUT RECOVERY] Approved recovery motion armed");

            ////////////////////////////////////

            const auto first = executeRecoveryMotion(
                *to_retract, goal, "recovery: to retract");

            if (first != MotionOutcome::SUCCESS) {
                requestRecoveryStop();
                // Keep admission owned until execution is terminal.
                finishRecoveryMotion();
                fail("Recovery retract motion failed");
                return;
            }

            auto measured_retract = move_group_->getCurrentState(2.0);

            if (!measured_retract ||
                !recoveryJointMatch(
                    *measured_retract, second_start, jmg)) {
                requestRecoveryStop();
                finishRecoveryMotion();
                fail("Robot not at second recovery leg start");
                return;
            }
            /////////////////////////////
            const auto second = executeRecoveryMotion(
                *to_destination, goal, "recovery: return to "+destination_name);

            if (second != MotionOutcome::SUCCESS) {
                requestRecoveryStop();
                finishRecoveryMotion();
                fail("Recovery return motion failed: "+destination_name);
                return;
            }

            if (!recoveryRobotStationary(jmg) || !recoveryHardwareReady() ||
                goal->is_canceling() || cut_stop_requested_.load()) {
                requestRecoveryStop();
                finishRecoveryMotion();
                fail("Recovery destination stop/hardware confirmation failed: "+destination_name);
                return;
            }
            auto measured_destination = move_group_->getCurrentState(2.0);

            if (!measured_destination || !robotStationaryConfirmed(std::chrono::milliseconds(300)) ||
                !recoveryJointMatch(*measured_destination, destination, jmg)) {
                requestRecoveryStop();
                finishRecoveryMotion();
                fail("Recovery destination not confirmed: "+destination_name);
                return;
            }

            const auto final_task=taskStateFreshness();
            if (goal->is_canceling() || cut_stop_requested_.load() ||
                !recoveryHardwareReady() || !final_task.fresh ||
                !hb_robot::recovery::geometryPermitted(final_task.state) ||
                !hb_robot::recovery::sameVersions(final_task.state,execution_state_) ||
                final_task.state.scene_id!=execution_state_.scene_id ||
                final_task.state.cut_environment_id!=execution_state_.cut_environment_id) {
                requestRecoveryStop();
                finishRecoveryMotion();
                fail("Recovery authorization lost at completion");
                return;
            }
            finishRecoveryMotion();
            if((!stored.consumed && stored.localization_started) ||
                (stored.pre_ignition_failure && stored.intervals.empty())) {
                const auto source=stored.station ? stored.station->context.source_plan_id : request->interrupted_plan_id;
                if(stored.pre_ignition_failure && source==request->interrupted_plan_id)
                    stored.consumed=false;
                stored.localization_started=false;
                if(source!=request->interrupted_plan_id) stored.superseded=true;
                auto original=stored_plans_.find(source);
                if(original!=stored_plans_.end() && !original->second.consumed) {
                    original->second.superseded=false;original->second.localization_started=false;
                    original->second.local_context=CutLocalContext{};
                }
            }

            //////////////////////////////////////////////////////

            result->success = true;
            result->home_reached = !recover_to_station;
            result->station_reached = recover_to_station;
            result->local_context_id = recover_to_station ? destination_context.context_id : "";
            result->interrupted = false;
            result->pose_revalidation_required = !taskStateFreshness().state.workpiece_pose_valid;
            result->message = "Recovery completed at "+destination_name;

            releaseGoalAdmission();
            goal->succeed(result);

            }
            bool CutProfileServer::latchObservedMotionStop(const char* reason)
{
    std::lock_guard<std::mutex> lock(stop_mutex_);

    // A timer seeing an already-latched stop is not a new stop event.
    if (cut_stop_requested_.load())
        return false;

    ++stop_generation_;
    cut_stop_requested_.store(true);

    RCLCPP_ERROR(
        get_logger(),
        "[CUT STOP FIRST] reason=%s "
        "generation=%llu motion_active=%d "
        "recovery_active=%d retreat_active=%d",
        reason,
        static_cast<unsigned long long>(stop_generation_.load()),
        int(motion_active_.load()),
        int(recovery_motion_active_.load()),
        int(retreat_active_.load()));

    return true;
}
    bool CutProfileServer::latchMotionStop(const char* reason)
{
    std::lock_guard<std::mutex> lock(stop_mutex_);

    const bool first_stop =
        !cut_stop_requested_.load();

    ++stop_generation_;
    cut_stop_requested_.store(true);

    if (first_stop) {
        RCLCPP_ERROR(
            get_logger(),
            "[CUT STOP FIRST] reason=%s "
            "generation=%llu motion_active=%d "
            "recovery_active=%d retreat_active=%d",
            reason,
            static_cast<unsigned long long>(
                stop_generation_.load()),
            int(motion_active_.load()),
            int(recovery_motion_active_.load()),
            int(retreat_active_.load()));
    }

    return first_stop;
}


}//namescape skills



int main (int argc, char** argv){
    rclcpp::init(argc,argv);
    auto options = rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<hb_robot_skills::CutProfileServer>(options);

    try{
    node->initialize();
    RCLCPP_INFO(node->get_logger(),"initalized cut profile server");
    }
    catch(std::exception &e){
        RCLCPP_FATAL(node->get_logger(),"%s",e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions{}, 4);

    executor.add_node(node);

    executor.spin();

    rclcpp::shutdown();

    return 0;
    // rclcpp::executors::MultiThreadedExecutor executor;
    // executor.add_node(node);
    // executor.spin();
    // rclcpp::shutdown();

    // return 0;
}
