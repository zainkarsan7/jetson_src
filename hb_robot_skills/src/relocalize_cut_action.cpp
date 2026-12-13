#include "hb_robot_skills/cut_profile_server.hpp"
#include "hb_robot_skills/workpiece_commit_validation.hpp"
#include "hb_robot_skills/motion/stopped_transit_join.hpp"
#include "hb_robot_skills/scene_refresh_retry.hpp"
#include <moveit/robot_state/conversions.h>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace hb_robot_skills {
using namespace std::chrono_literals;
namespace {
// Draw FK of the actual adapted process trajectory, not a transformed copy of
// the nominal marker. Height-controller extension is not part of this arm plan.
visualization_msgs::msg::MarkerArray localCutMarkers(
    const moveit::core::RobotModelConstPtr& model,const std::string& link,
    const motion::ExecutableCut& cut,const CutLocalContext& context,
    const std::string& plan_id,const std::vector<hb_robot::recovery::Interval>& intervals,
    const rclcpp::Time& stamp) {
  using Marker=visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray out;
  Marker clear;clear.action=Marker::DELETEALL;out.markers.push_back(clear);
  if(!model->hasLinkModel(link)) throw std::runtime_error("Local preview TCP link unavailable");
  const auto& variables=model->getVariableNames();
  int id=0;
  const auto add=[&](const auto& plan,const char* phase,float red,float green,float blue) {
    Marker line;
    line.header.frame_id=model->getModelFrame();line.header.stamp=stamp;
    line.ns=std::string("relocalized_")+phase;line.id=id++;
    line.type=Marker::LINE_STRIP;line.action=Marker::ADD;line.pose.orientation.w=1;
    line.scale.x=0.0015;line.color.r=red;line.color.g=green;line.color.b=blue;line.color.a=1;
    moveit::core::RobotState state(model);state.setToDefaultValues();
    moveit::core::robotStateMsgToRobotState(plan.start_state_,state);
    const auto& trajectory=plan.trajectory_.joint_trajectory;
    for(const auto& point:trajectory.points) {
      if(point.positions.size()!=trajectory.joint_names.size())
        throw std::runtime_error("Malformed local preview trajectory");
      for(size_t j=0;j<point.positions.size();++j) {
        if(!std::isfinite(point.positions[j]) ||
            std::find(variables.begin(),variables.end(),trajectory.joint_names[j])==variables.end())
          throw std::runtime_error("Invalid local preview joint");
        state.setVariablePosition(trajectory.joint_names[j],point.positions[j]);
      }
      state.update();const Eigen::Vector3d p=state.getGlobalLinkTransform(link).translation();
      geometry_msgs::msg::Point position;position.x=p.x();position.y=p.y();position.z=p.z();
      line.points.push_back(position);
    }
    if(line.points.empty()) throw std::runtime_error("Empty local preview process phase");
    out.markers.push_back(line);
    return line;
  };
  add(cut.process.approach,"approach",0.15f,0.55f,1.0f);
  const auto cutting=add(cut.process.cut,"cut",1.0f,0.55f,0.0f);
  add(cut.process.retract,"retract",0.7f,0.3f,1.0f);
  for(size_t endpoint=0;endpoint<2;++endpoint) {
    Marker label;label.header=cutting.header;label.ns="relocalized_labels";label.id=id++;
    label.type=Marker::TEXT_VIEW_FACING;label.action=Marker::ADD;label.pose.orientation.w=1;
    label.pose.position=endpoint?cutting.points.back():cutting.points.front();
    label.pose.position.z+=0.015;label.scale.z=0.009;
    label.color=cutting.color;label.text=endpoint?"CUT END":"CUT START";
    out.markers.push_back(label);
  }
  Marker title;title.header=cutting.header;title.ns="relocalized_labels";title.id=id++;
  title.type=Marker::TEXT_VIEW_FACING;title.action=Marker::ADD;title.pose.orientation.w=1;
  title.pose.position=cutting.points[cutting.points.size()/2];title.pose.position.z+=0.04;
  title.scale.z=0.009;title.color=cutting.color;
  std::ostringstream text;text<<(context.nominal_fallback_approved?"APPROVED GLOBAL UNCORRECTED ":"RELOCALIZED ")<<context.feature_id<<" (planned "<<link<<")\n"<<plan_id;
  text<<"\ncontext="<<context.context_id;
  for(const auto& interval:intervals) if(interval.segment_id==context.feature_id)
    text<<"\ns=["<<std::fixed<<std::setprecision(3)<<interval.s0<<", "<<interval.s1<<"]";
  title.text=text.str();out.markers.push_back(title);
  return out;
}
} // namespace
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
  if(!has_parameter("relocalization.scene_refresh_attempts"))
    declare_parameter<int>("relocalization.scene_refresh_attempts",3);
  if(!has_parameter("relocalization.scene_refresh_retry_delay_ms"))
    declare_parameter<int>("relocalization.scene_refresh_retry_delay_ms",250);
  const auto attempts=static_cast<int>(get_parameter("relocalization.scene_refresh_attempts").as_int());
  const auto delay=get_parameter("relocalization.scene_refresh_retry_delay_ms").as_int();
  SceneRefreshPolicy{attempts,std::chrono::milliseconds(delay)}.validate();
  if(!has_parameter("relocalize_cut")) declare_parameter<bool>("relocalize_cut",false);
  relocalize_cut_=get_parameter("relocalize_cut").as_bool();
  if(relocalize_cut_ && cut_planning_mode_!=CutPlanningMode::Independent)
    throw std::invalid_argument("relocalize_cut requires independent cutting mode");
  if(relocalize_cut_) {
    move_group_->setEndEffectorLink(plasma_link_);
    relocalizer_=std::make_unique<CutRelocalizer>(shared_from_this(),*move_group_,
        transit_velocity_scaling_,transit_acceleration_scaling_);
    local_context_pub_=create_publisher<CutLocalContext>("/cut_profile/local_context",rclcpp::QoS(1).transient_local());
    const auto preview_qos=rclcpp::QoS(1).reliable().transient_local();
    local_cut_markers_pub_=create_publisher<visualization_msgs::msg::MarkerArray>(
        "/cut_profile/relocalized_plan",preview_qos);
    local_cut_trajectory_pub_=create_publisher<moveit_msgs::msg::DisplayTrajectory>(
        "/cut_profile/relocalized_preview",preview_qos);
    visualization_msgs::msg::MarkerArray clear;visualization_msgs::msg::Marker marker;
    marker.action=visualization_msgs::msg::Marker::DELETEALL;clear.markers.push_back(marker);
    local_cut_markers_pub_->publish(clear);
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
  const auto clear_local_preview=[&] {
    visualization_msgs::msg::MarkerArray clear;visualization_msgs::msg::Marker marker;
    marker.action=visualization_msgs::msg::Marker::DELETEALL;clear.markers.push_back(marker);
    if(local_cut_markers_pub_) local_cut_markers_pub_->publish(clear);
    if(local_cut_trajectory_pub_) local_cut_trajectory_pub_->publish(moveit_msgs::msg::DisplayTrajectory{});
  };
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
    clear_local_preview();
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
      const SceneRefreshPolicy policy{
          static_cast<int>(get_parameter("relocalization.scene_refresh_attempts").as_int()),
          std::chrono::milliseconds(get_parameter("relocalization.scene_refresh_retry_delay_ms").as_int())};
      const auto guard=[&] {
        if(stationary_session) {
          if(control_canceled()) throw std::runtime_error("Planning scene refresh canceled/invalidated");
          relocalizer_->checkStationarySupervision(*stationary_session,phase.c_str());
        } else if(canceled()) throw std::runtime_error("Planning scene refresh admission invalidated");
      };
      const auto started=std::chrono::steady_clock::now();
      const auto refreshed=retrySceneRefresh(policy,
          [&] { return planning_scene_monitor_->requestPlanningSceneState("/get_planning_scene"); },
          guard,
          [&](std::chrono::milliseconds delay) {
            const auto deadline=std::chrono::steady_clock::now()+delay;
            while(std::chrono::steady_clock::now()<deadline) {
              guard();
              std::this_thread::sleep_until(std::min(deadline,std::chrono::steady_clock::now()+20ms));
            }
          },
          [&](const char* stage,int attempt) {
            RCLCPP_INFO(get_logger(),
                "[RELOCALIZE SCENE REFRESH] feature=%s phase=%s stage=%s attempt=%d/%d elapsed_ms=%.1f retained_measurement=%d recapture=0",
                stored.station->context.feature_id.c_str(),phase.c_str(),stage,attempt,policy.attempts,
                std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count(),
                int(stationary_session.has_value() && stored.local_context.localized));
          });
      if(!refreshed.confirmed)
        throw std::runtime_error("Cannot refresh local parent planning scene: bounded retries exhausted (attempts="+
            std::to_string(refreshed.attempts)+")");
      planning_scene_monitor::LockedPlanningSceneRO locked(planning_scene_monitor_);
      guard();
      return localCutScene(locked->diff(),CutLocalContext{});
    };
    const auto publish=[&](const std::vector<CutRelocalizer::Plan>& plans,bool retain=false) {
      moveit_msgs::msg::DisplayTrajectory display;display.model_id=move_group_->getRobotModel()->getName();
      display.trajectory_start=plans.front().start_state_;
      for(const auto& p:plans) display.trajectory.push_back(p.trajectory_);
      if(retain) {
        // One continuous preview timeline makes every leg scrubbable, including
        // the station return and home leg. It is never used for execution.
        moveit_msgs::msg::RobotTrajectory joined;std::string error;
        bool compatible=true;
        for(const auto& p:plans) {
          if(!p.trajectory_.multi_dof_joint_trajectory.points.empty() ||
              !motion::appendStoppedJointTrajectory(joined.joint_trajectory,
                  p.trajectory_.joint_trajectory,0.02,error)) {compatible=false;break;}
        }
        if(compatible) display.trajectory={std::move(joined)};
        else RCLCPP_WARN(get_logger(),"[RELOCALIZED PREVIEW] retaining separate phases: %s",error.c_str());
        local_cut_trajectory_pub_->publish(display);
      }
      display_traj_pub_->publish(display);
    };
    auto parent=scene();
    if(stored.retained_residual) {
      phase="retained_recut_validation";
      if(!cutContextReady(stored.local_context) || !localBaselineMatches(stored.local_context,state))
        throw std::runtime_error("Retained recut measurement is no longer valid");
      const auto& cut=stored.executable.cuts.front();
      for(const auto* p:{&cut.transit_in,&cut.process.approach,&cut.process.cut,&cut.process.retract,&*cut.transit_out}) {
        if(canceled() || !relocalizer_->pathValid(*p,parent,stored.local_context))
          throw std::runtime_error("Retained recut trajectory no longer valid");
      }
      for(const auto* p:{&cut.transit_in,&*cut.transit_out})
        if(!relocalizer_->transitPathValid(*p,parent,stored.local_context))
          throw std::runtime_error("Retained recut transit no longer satisfies workpiece clearance");
      const auto markers=localCutMarkers(move_group_->getRobotModel(),plasma_link_,cut,
          stored.local_context,result->plan_id,stored.intervals,now());
      if(cut.retain_residual_exit) publish({cut.transit_in,cut.process.approach,cut.process.cut,cut.process.retract},true);
      else publish({cut.transit_in,cut.process.approach,cut.process.cut,cut.process.retract,*cut.transit_out},true);
      local_cut_markers_pub_->publish(markers);local_context_pub_->publish(stored.local_context);
      if(canceled()) throw std::runtime_error("Retained recut handoff canceled/invalidated");
      result->local_context=stored.local_context;result->success=true;
      RCLCPP_INFO(get_logger(),
          "[RELOCALIZE REUSE] plan=%s parent=%s context=%s fresh_capture=0 adaptation=0 station_motion=0; same corrected residual, ExecuteRecut approval required",
          result->plan_id.c_str(),stored.parent_id.c_str(),stored.local_context.context_id.c_str());
      finish("Retained local correction and station validated; recut awaits its own approval");
      return;
    }
    auto station_transit=stored.station->to_station;
    const auto parked=move_group_->getCurrentState(2.0);
    if(!parked) throw std::runtime_error("Cannot obtain current robot state for station entry");
    const auto station_state=getFinalState(station_transit);
    const auto* station_group=station_state.getJointModelGroup(planning_group_);
    moveit::core::RobotState saved_start(move_group_->getRobotModel());
    moveit::core::robotStateMsgToRobotState(station_transit.start_state_,saved_start);
    const bool already_at_station=parked && parked->distance(station_state,station_group)<0.005;
    if(already_at_station) {
      station_transit=relocalizer_->transit(*parked,*parked,parent,canceled);
      RCLCPP_INFO(get_logger(),"[RELOCALIZE REUSE STATION] plan=%s already at saved station; approved hold then fresh acquisition, no home traverse",result->plan_id.c_str());
    } else if(parked->distance(saved_start,station_group)>0.02) {
      // A contained/deferred feature may leave the arm away from home or its
      // previous station. Retain this feature's destination; plan only the new
      // connector from the measured stop, never replay the old starting leg.
      phase="current_to_station_planning";
      station_transit=relocalizer_->transit(*parked,station_state,parent,canceled);
      RCLCPP_INFO(get_logger(),
          "[RELOCALIZE STATION ENTRY] feature=%s plan=%s source=measured_current_state destination=saved_station; new connector requires approval",
          stored.station->context.feature_id.c_str(),result->plan_id.c_str());
    }
    if(!relocalizer_->transitPathValid(station_transit,parent,CutLocalContext{}))
      throw std::runtime_error("Station transit no longer valid");
    publish({station_transit});
    {
      std::lock_guard<std::mutex> lock(approval_mutex_);
      motion_approved_=false;motion_rejected_=false;approval_pending_=true;
      approval_operation_="relocalize/"+result->plan_id;
    }
    auto feedback=std::make_shared<RelocalizeCut::Feedback>();feedback->stage="approve_cut_motion: transit to shared inspection station";
    handle->publish_feedback(feedback);
    RCLCPP_WARN(get_logger(),"[RELOCALIZE APPROVAL] feature=%s plan=%s awaiting approve_cut_motion; torch remains OFF",stored.station->context.feature_id.c_str(),result->plan_id.c_str());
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
    moveit::core::robotStateMsgToRobotState(station_transit.start_state_,start);
    const auto* jmg=start.getJointModelGroup(planning_group_);
    if(!actual || actual->distance(start,jmg)>0.02 ||
        (already_at_station && actual->distance(station_state,jmg)>=0.005) || canceled() ||
        !relocalizer_->transitPathValid(station_transit,parent,CutLocalContext{}))
      throw std::runtime_error("Station start/scene changed after approval");
    if(!setFlapClosed(false,control_canceled)) throw std::runtime_error("Cannot open camera flap");
    // Write ahead: a canceled/timed-out relocalization may need robot recovery,
    // but does not consume a cut or increment its physical execution epoch.
    phase="station_motion";
    if(canceled()) throw std::runtime_error("Station motion admission denied");
    stored.localization_started=true;result->motion_started=true;
    execution_state_=state;
    if(!already_at_station) {
      localization_motion_active_=true;
      const auto motion=move_group_->execute(station_transit);
      localization_motion_active_=false;
      if(!motion) throw std::runtime_error("Pre-cut station motion interrupted");
    }
    if(control_canceled()) throw std::runtime_error("Pre-cut station motion interrupted");
    if(!waitForRobotStationary(3s,300ms)) throw std::runtime_error("Station stop not confirmed");
    auto& measurement_token=stationary_session.emplace(relocalizer_->stationarySession());
    feedback->stage="acquiring local workpiece measurement";handle->publish_feedback(feedback);
    const auto reference=latestWorkpieceReference();
    if(!reference || workpiece::referenceId(*reference)!=state.scene_id)
      throw std::runtime_error("Reference changed before local acquisition");
    std::optional<CutLocalContext> completed_context;
    std::optional<motion::ExecutableCut> completed_cut;
    std::string completed_id;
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
        const auto adjusted=relocalizer_->adapt(stored.executable.cuts.front(),*stored.station,context,parent,computation_canceled);
        stored.local_context=context;result->local_context=context;
        if(computation_canceled()) throw std::runtime_error("Local adaptation canceled/invalidated");
        // Publication can block: recheck continuity after publishing previews,
        // before making the plan executable or superseding its original parent.
        phase="local_handoff";
        const std::string preview_id="cut_local_"+std::to_string(now().nanoseconds())+"_"+std::to_string(++next_plan_);
        const auto markers=localCutMarkers(move_group_->getRobotModel(),plasma_link_,adjusted,
            context,preview_id,stored.intervals,now());
        CutRelocalizer::Plan home;home.start_state_=context.home_start;home.trajectory_=context.home_trajectory;
        publish({adjusted.transit_in,adjusted.process.approach,adjusted.process.cut,adjusted.process.retract,*adjusted.transit_out,home},true);
        local_cut_markers_pub_->publish(markers);
        local_context_pub_->publish(context);
        if(computation_canceled()) throw std::runtime_error("Local handoff canceled/invalidated");
        completed_id=preview_id;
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
        clear_local_preview();
        stored.local_context=CutLocalContext{};
        result->local_context=stored.station->context;
        local_context_pub_->publish(result->local_context);
        RCLCPP_WARN(get_logger(),"[RELOCALIZE REACQUIRE] attempt=%u discarded_measurement=1 %s; waiting at existing station, no new motion",
            attempt,retry.what());
        // Keep the motion epoch: later STABLE feedback cannot erase movement.
        // The next measure() creates new clouds and a new acquisition boundary.
      } catch(const LocalFitRejected& rejection) {
        // Quality-only fallback. Cancellation, stale/moving supervision, bad
        // routes and hardware faults never enter this approval path.
        phase="nominal_fallback_validation";
        if(canceled()) throw std::runtime_error("Nominal fallback admission invalidated");
        relocalizer_->checkStationarySupervision(measurement_token,phase.c_str());
        auto nominal=stored.executable.cuts.front();
        auto context=stored.station->context;
        context.localized=false;context.nominal_fallback_approved=false;
        context.correction=geometry_msgs::msg::Transform{};context.correction.rotation.w=1.0;
        nominal.transit_in=stored.station->station_to_entry;
        nominal.transit_out=stored.station->exit_to_station;
        parent=scene();
        const auto validate_nominal=[&] {
          for(const auto* p:{&nominal.transit_in,&nominal.process.approach,&nominal.process.cut,
                            &nominal.process.retract,&*nominal.transit_out})
            if(!relocalizer_->pathValid(*p,parent,context))
              throw std::runtime_error("Nominal fallback route no longer collision-valid");
          CutRelocalizer::Plan home;home.start_state_=context.home_start;home.trajectory_=context.home_trajectory;
          for(const auto* p:{&nominal.transit_in,&*nominal.transit_out})
            if(!relocalizer_->transitPathValid(*p,parent,context))
              throw std::runtime_error("Nominal fallback transit violates workpiece clearance");
          if(!relocalizer_->transitPathValid(home,parent,context,true))
            throw std::runtime_error("Nominal fallback station-to-home route no longer valid");
        };
        validate_nominal();
        publish({nominal.transit_in,nominal.process.approach,nominal.process.cut,
                 nominal.process.retract,*nominal.transit_out},true);
        {
          std::lock_guard<std::mutex> lock(approval_mutex_);
          motion_approved_=false;motion_rejected_=false;approval_pending_=true;
          approval_operation_="GLOBAL_UNCORRECTED/"+context.feature_id+"/"+result->plan_id;
        }
        phase="nominal_fallback_approval";
        feedback->stage="approve_cut_motion: USE GLOBAL UNCORRECTED GEOMETRY after "+std::string(rejection.what());
        handle->publish_feedback(feedback);
        RCLCPP_WARN(get_logger(),"[GLOBAL FALLBACK APPROVAL] feature=%s plan=%s reason='%s' correction=IDENTITY; explicit approval required, followed by separate ExecuteCut approval; torch OFF",
            context.feature_id.c_str(),result->plan_id.c_str(),rejection.what());
        for(;;) {
          if(canceled()) throw std::runtime_error("Nominal fallback approval canceled/invalidated");
          relocalizer_->checkStationarySupervision(measurement_token,phase.c_str());
          std::unique_lock<std::mutex> lock(approval_mutex_);
          if(motion_rejected_) {result->approval_rejected=true;throw std::runtime_error("Operator rejected global uncorrected plan");}
          if(motion_approved_) {approval_pending_=false;approval_operation_.clear();break;}
          approval_cv_.wait_for(lock,50ms);
        }
        parent=scene();validate_nominal();
        const auto actual=move_group_->getCurrentState(2.0);
        moveit::core::RobotState start(move_group_->getRobotModel());
        moveit::core::robotStateMsgToRobotState(nominal.transit_in.start_state_,start);
        if(!actual || actual->distance(start,start.getJointModelGroup(planning_group_))>0.02 || canceled())
          throw std::runtime_error("Nominal fallback station/start changed after approval");
        relocalizer_->checkStationarySupervision(measurement_token,phase.c_str());
        context.nominal_fallback_approved=true;context.header.stamp=now();
        completed_id="cut_global_approved_"+std::to_string(now().nanoseconds())+"_"+std::to_string(++next_plan_);
        local_cut_markers_pub_->publish(localCutMarkers(move_group_->getRobotModel(),plasma_link_,nominal,
            context,completed_id,stored.intervals,now()));
        local_context_pub_->publish(context);
        if(canceled()) throw std::runtime_error("Nominal fallback handoff invalidated");
        relocalizer_->checkStationarySupervision(measurement_token,phase.c_str());
        completed_context=context;completed_cut=nominal;break;
      }
    }
    if(!completed_context || !completed_cut)
      throw std::runtime_error("Relocalization stopped: ROS shutdown");
    // Commit only after leaving the retry block: map insertion may invalidate
    // stored, and no subsequent exception may restart using that reference.
    const auto source_id=result->plan_id;
    const std::string id=completed_id;
    StoredPlan adapted=stored;
    adapted.executable.plan_id=id;adapted.executable.cuts={std::move(*completed_cut)};
    adapted.local_context=*completed_context;
    adapted.consumed=false;adapted.superseded=false;
    stored_plans_.emplace(id,std::move(adapted));
    stored_plans_.at(source_id).superseded=true;
    result->plan_id=id;result->local_context=*completed_context;result->success=true;
    RCLCPP_INFO(get_logger(),"[RELOCALIZED PREVIEW] feature=%s plan=%s context=%s markers=/cut_profile/relocalized_plan trajectory=/cut_profile/relocalized_preview; orange=cut blue=approach violet=retract; arm TCP, excludes live height extension",
        completed_context->feature_id.c_str(),id.c_str(),completed_context->context_id.c_str());
    finish(completed_context->nominal_fallback_approved ?
        "Operator approved GLOBAL UNCORRECTED geometry; cut awaits separate ExecuteCut approval" :
        "Local plan stored; global scene unchanged. Adjusted cut awaits its own approval");
  } catch(const std::exception& error) {
    clear_local_preview();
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
      if(stored!=stored_plans_.end()) {
        stored->second.local_context=CutLocalContext{};
        if(stored->second.station) result->local_context=stored->second.station->context;
      }
      result->local_context.localized=false;
      result->local_context.nominal_fallback_approved=false;
      local_context_pub_->publish(result->local_context);
      RCLCPP_ERROR(get_logger(),"[RELOCALIZE MEASUREMENT INVALIDATED] %s",failure.c_str());
    }
    if(localization_motion_active_) requestCutStop();
    finish(failure);
  }
}
} // namespace hb_robot_skills
