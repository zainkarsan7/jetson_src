#include "hb_robot_skills/cut_profile_server.hpp"
#include "hb_robot_skills/workpiece_commit_validation.hpp"
#include <moveit/robot_state/conversions.h>
#include <sstream>

namespace hb_robot_skills {
using namespace std::chrono_literals;
// Used only for admission/physical station motion, never for stationary processing.
std::string CutProfileServer::relocalizationMotionFailure(const TaskState& expected) const {
  const auto task=taskStateFreshness();
  const auto& state=task.state;
  std::string failed;
  const auto require=[&](bool ok,const char* predicate) {
    if(!ok) {if(!failed.empty()) failed+=",";failed+=predicate;}
  };
  require(task.received,"task_received");require(task.fresh,"task_fresh");
  require(state.supervision_valid,"task_supervision_valid");require(state.imu_stable,"task_imu_stable");
  require(state.scene_valid,"scene_valid");require(state.workpiece_pose_valid,"pose_valid");
  require(!state.motion_fault_active,"no_motion_fault");require(!state.process_fault_active,"no_process_fault");
  require(hb_robot::recovery::sameVersions(state,expected),"baseline_versions");
  require(state.scene_id==expected.scene_id,"reference_identity");
  require(state.cut_environment_id==expected.cut_environment_id,"environment_identity");
  double height_age=-1;HeightStatus height;
  bool io_fresh=false,torch_fault=false;int output=-1,transfer=-1;
  if(process_enabled_) {
    require(bool(torch_controller_),"torch_present");
    if(torch_controller_) {
      io_fresh=torch_controller_->hasFreshIO();torch_fault=torch_controller_->hasFault();
      const auto telemetry=torch_controller_->snapshot();
      if(telemetry.output_on) output=*telemetry.output_on;
      if(telemetry.transfer_detected) transfer=*telemetry.transfer_detected;
      require(io_fresh,"torch_io_fresh");require(!torch_fault,"torch_no_fault");
      require(output==0,"torch_output_off");require(transfer==0,"torch_transfer_low");
    }
    HeightClock::time_point at;
    {std::lock_guard<std::mutex> lock(height_mutex_);height=height_status_;at=HeightClock::now();}
    const bool received=height.received!=HeightClock::time_point{};
    if(received) height_age=std::chrono::duration<double,std::milli>(at-height.received).count();
    require(received,"height_received");
    require(received && at>=height.received && at-height.received<=std::chrono::milliseconds(height_status_timeout_ms_),"height_fresh");
    require(height.configured,"height_configured");require(!height.calibration,"height_not_calibrating");
    require(height.session!=0,"height_session");require(height.state=="HOME","height_home");
    require(height.fault==0,"height_no_fault");require(height.position==0,"height_position_zero");
    require(height.switch_active,"height_switch_active");require(height.referenced,"height_referenced");
    require(!height.tracking,"height_not_tracking");
  }
  if(failed.empty()) return {};
  std::ostringstream detail;
  detail << "predicate=" << failed << " task_age_ms=" << task.age_ms
         << " task_limit_ms=" << task_state_timeout_ms_ << " geometry=" << state.geometry_version << "/" << expected.geometry_version
         << " pose=" << state.pose_version << "/" << expected.pose_version << " scene=" << state.scene_version << "/" << expected.scene_version
         << " reference='" << state.scene_id << "'/'" << expected.scene_id << "' environment='"
         << state.cut_environment_id << "'/'" << expected.cut_environment_id << "'";
  if(process_enabled_) detail << " io_fresh=" << io_fresh << " torch_fault=" << torch_fault << " output=" << output
      << " transfer=" << transfer << " height_age_ms=" << height_age << " height_limit_ms=" << height_status_timeout_ms_
      << " height_state=" << height.state << " height_fault=" << height.fault << " height_session=" << height.session;
  return detail.str();
}

void CutProfileServer::initializeRelocalization() {
  if(!has_parameter("relocalize_cut")) declare_parameter<bool>("relocalize_cut",false);
  relocalize_cut_=get_parameter("relocalize_cut").as_bool();
  if(relocalize_cut_ && cut_planning_mode_!=CutPlanningMode::Independent)
    throw std::invalid_argument("relocalize_cut requires independent cutting mode");
  if(relocalize_cut_) {
    move_group_->setEndEffectorLink(plasma_link_);
    relocalizer_=std::make_unique<CutRelocalizer>(shared_from_this(),*move_group_,
        transit_velocity_scaling_,transit_acceleration_scaling_);
    local_context_pub_=create_publisher<CutLocalContext>("/cut_profile/local_context",rclcpp::QoS(1).transient_local());
  }
  relocalize_server_=rclcpp_action::create_server<RelocalizeCut>(this,"relocalize_cut",
    [this](const auto&,auto goal) {
      if(!relocalizer_ || goal->plan_id.empty() || goal->cut_id.empty() ||
          escape_busy_ || recovery_busy_ || skip_motion_) return rclcpp_action::GoalResponse::REJECT;
      bool idle=false;
      return busy_.compare_exchange_strong(idle,true) ?
          rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
    },[this](const auto&) {
      requestCutStop();return rclcpp_action::CancelResponse::ACCEPT;
    },[this](const std::shared_ptr<RelocalizeHandle> handle) {
      std::lock_guard<std::mutex> lock(worker_mutex_);
      if(worker_.joinable()) worker_.join();
      worker_=std::thread([this,handle]{relocalizeCut(handle);});
    });
}

void CutProfileServer::relocalizeCut(const std::shared_ptr<RelocalizeHandle>& handle) {
  std::lock_guard<std::mutex> ownership(execution_mutex_);
  std::string phase="admission",first_guard_failure;
  std::optional<CutRelocalizer::MeasurementToken> stationary_session;
  auto result=std::make_shared<RelocalizeCut::Result>();
  result->plan_id=handle->get_goal()->plan_id;
  const auto finish=[&](const std::string& reason) {
    localization_motion_active_=false;
    {std::lock_guard<std::mutex> lock(approval_mutex_);approval_pending_=false;approval_operation_.clear();}
    result->message=reason;
    if(!first_guard_failure.empty()) result->message+="; "+first_guard_failure;
    RCLCPP_INFO(get_logger(),"[RELOCALIZE CUT] plan=%s success=%d moved=%d: %s",
        result->plan_id.c_str(),result->success,result->motion_started,result->message.c_str());
    releaseGoalAdmission();
    if(handle->is_canceling()) handle->canceled(result);
    else if(result->success) handle->succeed(result);
    else handle->abort(result);
  };
  try {
    auto found=stored_plans_.find(result->plan_id);
    if(found==stored_plans_.end()) throw std::runtime_error("Stored feature plan not found");
    auto& stored=found->second;
    if(stored.cut_id!=handle->get_goal()->cut_id || !stored.station || stored.consumed || stored.superseded ||
        stored.executable.cuts.size()!=1) throw std::runtime_error("Feature is not eligible for relocalization");
    result->local_context=stored.station->context;
    const auto generation=stop_generation_.load();
    const auto reject_guard=[&](const std::string& reason) {
      if(first_guard_failure.empty()) {
        first_guard_failure="stage="+phase+" "+reason;
        RCLCPP_ERROR(get_logger(),"[RELOCALIZE GUARD FAILED] %s",first_guard_failure.c_str());
      }
      return true;
    };
    // Cached identity/validity is bookkeeping; transport age is deliberately not
    // an acquisition/ICP/planning predicate. ExecuteCut rechecks live admission.
    const auto control_canceled=[&] {
      if(!rclcpp::ok()) return reject_guard("predicate=ros_running");
      if(handle->is_canceling()) return reject_guard("predicate=action_not_canceled");
      if(escape_busy_.load()) return reject_guard("predicate=no_escape");
      if(stop_generation_.load()!=generation) return reject_guard("predicate=stop_generation_unchanged");
      TaskState live;
      {std::lock_guard<std::mutex> lock(task_mutex_);live=task_state_;}
      if(!live.scene_valid) return reject_guard("predicate=scene_valid");
      if(!live.workpiece_pose_valid) return reject_guard("predicate=pose_valid");
      const auto& baseline=stored.station->context.baseline;
      if(!hb_robot::recovery::sameVersions(baseline,live)) return reject_guard("predicate=baseline_versions");
      if(baseline.scene_id!=live.scene_id) return reject_guard("predicate=reference_identity");
      if(baseline.cut_environment_id!=live.cut_environment_id) return reject_guard("predicate=environment_identity");
      return false;
    };
    const auto canceled=[&] {
      if(control_canceled()) return true;
      const auto failure=relocalizationMotionFailure(stored.station->context.baseline);
      return !failure.empty() && reject_guard(failure);
    };
    if(canceled()) throw std::runtime_error("Relocalization admission denied");
    const TaskState state=taskStateFreshness().state;
    {
      std::lock_guard<std::mutex> lock(stop_mutex_);
      if(stop_generation_.load()!=generation || escape_busy_ || handle->is_canceling())
        throw std::runtime_error("stage=admission predicate=no_new_stop");
      cut_stop_requested_=false;
    }
    const auto scene=[&] {
      if(!planning_scene_monitor_->requestPlanningSceneState("/get_planning_scene"))
        throw std::runtime_error("Cannot refresh local parent planning scene");
      planning_scene_monitor::LockedPlanningSceneRO locked(planning_scene_monitor_);
      return localCutScene(locked->diff(),CutLocalContext{});
    };
    const auto publish=[&](const std::vector<CutRelocalizer::Plan>& plans) {
      moveit_msgs::msg::DisplayTrajectory display;display.model_id=move_group_->getRobotModel()->getName();
      display.trajectory_start=plans.front().start_state_;
      for(const auto& p:plans) display.trajectory.push_back(p.trajectory_);
      display_traj_pub_->publish(display);
    };
    auto parent=scene();
    if(!relocalizer_->pathValid(stored.station->to_station,parent,CutLocalContext{}))
      throw std::runtime_error("Station transit no longer valid");
    publish({stored.station->to_station});
    {
      std::lock_guard<std::mutex> lock(approval_mutex_);
      motion_approved_=false;motion_rejected_=false;approval_pending_=true;
      approval_operation_="relocalize/"+result->plan_id;
    }
    auto feedback=std::make_shared<RelocalizeCut::Feedback>();feedback->stage="approve_cut_motion: transit to shared inspection station";
    handle->publish_feedback(feedback);
    RCLCPP_WARN(get_logger(),"[RELOCALIZE APPROVAL] plan=%s awaiting approve_cut_motion; torch remains OFF",result->plan_id.c_str());
    phase="station_approval";
    for(;;) {
      if(canceled() || !rclcpp::ok()) throw std::runtime_error("Station approval canceled/invalidated");
      std::unique_lock<std::mutex> lock(approval_mutex_);
      if(motion_rejected_) {result->approval_rejected=true;throw std::runtime_error("Operator rejected pre-cut station transit");}
      if(motion_approved_) {approval_pending_=false;approval_operation_.clear();break;}
      approval_cv_.wait_for(lock,50ms);
    }
    phase="station_preflight";
    parent=scene();
    auto actual=move_group_->getCurrentState(2.0);
    moveit::core::RobotState start(move_group_->getRobotModel());
    moveit::core::robotStateMsgToRobotState(stored.station->to_station.start_state_,start);
    const auto* jmg=start.getJointModelGroup(planning_group_);
    if(!actual || actual->distance(start,jmg)>0.02 || canceled() ||
        !relocalizer_->pathValid(stored.station->to_station,parent,CutLocalContext{}))
      throw std::runtime_error("Station start/scene changed after approval");
    if(!setFlapClosed(false)) throw std::runtime_error("Cannot open camera flap");
    // Write ahead: a canceled/timed-out relocalization may need robot recovery,
    // but does not consume a cut or increment its physical execution epoch.
    phase="station_motion";
    if(canceled()) throw std::runtime_error("Station motion admission denied");
    stored.localization_started=true;result->motion_started=true;
    execution_state_=state;localization_motion_active_=true;
    const auto motion=move_group_->execute(stored.station->to_station);
    localization_motion_active_=false;
    if(!motion || control_canceled()) throw std::runtime_error("Pre-cut station motion interrupted");
    if(!waitForRobotStationary(3s,300ms)) throw std::runtime_error("Station stop not confirmed");
    auto& measurement_token=stationary_session.emplace(relocalizer_->stationarySession());
    feedback->stage="acquiring local workpiece measurement";handle->publish_feedback(feedback);
    const auto reference=latestWorkpieceReference();
    if(!reference || workpiece::referenceId(*reference)!=state.scene_id)
      throw std::runtime_error("Reference changed before local acquisition");
    std::optional<CutLocalContext> completed_context;
    std::optional<motion::ExecutableCut> completed_cut;
    RCLCPP_INFO(get_logger(),"[RELOCALIZE POLICY] stationary gaps hold/reacquire; observed movement invalidates measurement; motion watchdogs unchanged");
    for(unsigned attempt=1;rclcpp::ok();++attempt) {
      phase="stationary_wait";
      feedback->stage="waiting for fresh stable platform supervision";handle->publish_feedback(feedback);
      relocalizer_->awaitStationarySupervision(measurement_token,control_canceled);
      try {
        try {
        phase="local_measurement";
        feedback->stage="acquiring fresh local frame batch, attempt="+std::to_string(attempt);handle->publish_feedback(feedback);
        auto context=relocalizer_->measure(*stored.station,*reference,stored.geometry,measurement_token,control_canceled);
        stored.local_context=context;
        result->local_context=context;
        const auto computation_canceled=[&] {
          if(control_canceled()) return true;
          relocalizer_->checkStationarySupervision(measurement_token,phase.c_str());
          return false;
        };
        phase="local_adaptation";
        feedback->stage="adapting cut in private scene";handle->publish_feedback(feedback);
        parent=scene();
        const auto adjusted=relocalizer_->adapt(stored.executable.cuts.front(),context,parent,computation_canceled);
        if(computation_canceled()) throw std::runtime_error("Local adaptation canceled/invalidated");
        // Publication can block: recheck continuity after publishing previews,
        // before making the plan executable or superseding its original parent.
        phase="local_handoff";
        CutRelocalizer::Plan home;home.start_state_=context.home_start;home.trajectory_=context.home_trajectory;
        publish({adjusted.transit_in,adjusted.process.approach,adjusted.process.cut,adjusted.process.retract,*adjusted.transit_out,home});
        local_context_pub_->publish(context);
        if(computation_canceled()) throw std::runtime_error("Local handoff canceled/invalidated");
        completed_context=std::move(context);
        completed_cut=adjusted;
        break;
        } catch(const std::exception&) {
          // A planner/fit can fail before its next cancellation check. Diagnose
          // any intervening gap or movement before treating that as a fit error.
          if(!control_canceled())
            relocalizer_->checkStationarySupervision(measurement_token,phase.c_str());
          throw;
        }
      } catch(const StationaryMeasurementRetry& retry) {
        stored.local_context=CutLocalContext{};
        result->local_context.localized=false;
        local_context_pub_->publish(result->local_context);
        RCLCPP_WARN(get_logger(),"[RELOCALIZE REACQUIRE] attempt=%u discarded_measurement=1 %s; waiting at existing station, no new motion",
            attempt,retry.what());
        // Keep the motion epoch: later STABLE feedback cannot erase movement.
        // The next measure() creates new clouds and a new acquisition boundary.
      }
    }
    if(!completed_context || !completed_cut)
      throw std::runtime_error("Relocalization stopped: ROS shutdown");
    // Commit only after leaving the retry block: map insertion may invalidate
    // stored, and no subsequent exception may restart using that reference.
    const auto source_id=result->plan_id;
    const std::string id="cut_local_"+std::to_string(now().nanoseconds())+"_"+std::to_string(++next_plan_);
    StoredPlan adapted=stored;
    adapted.executable.plan_id=id;adapted.executable.cuts={std::move(*completed_cut)};
    adapted.local_context=*completed_context;
    adapted.consumed=false;adapted.superseded=false;
    stored_plans_.emplace(id,std::move(adapted));
    stored_plans_.at(source_id).superseded=true;
    result->plan_id=id;result->local_context=*completed_context;result->success=true;
    finish("Local plan stored; global scene unchanged. Adjusted cut awaits its own approval");
  } catch(const std::exception& error) {
    std::string failure=error.what();
    bool invalidated=dynamic_cast<const StationaryMeasurementInvalidated*>(&error)!=nullptr;
    if(stationary_session) {
      try { relocalizer_->checkStationarySupervision(*stationary_session,phase.c_str()); }
      catch(const StationaryMeasurementInvalidated& movement) {
        if(!invalidated) failure+="; "+std::string(movement.what());
        invalidated=true;
      } catch(const StationaryMeasurementRetry&) {}
    }
    if(invalidated) {
      const auto stored=stored_plans_.find(result->plan_id);
      if(stored!=stored_plans_.end()) stored->second.local_context=CutLocalContext{};
      result->local_context.localized=false;
      local_context_pub_->publish(result->local_context);
      RCLCPP_ERROR(get_logger(),"[RELOCALIZE MEASUREMENT INVALIDATED] %s",failure.c_str());
    }
    if(localization_motion_active_) requestCutStop();
    finish(failure);
  }
}
} // namespace hb_robot_skills
