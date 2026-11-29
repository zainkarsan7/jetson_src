#include "hb_robot_skills/cut_profile_server.hpp"
#include "hb_robot_skills/workpiece_commit_validation.hpp"
#include <moveit/robot_state/conversions.h>

namespace hb_robot_skills {
using namespace std::chrono_literals;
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
  auto result=std::make_shared<RelocalizeCut::Result>();
  result->plan_id=handle->get_goal()->plan_id;
  const auto finish=[&](const std::string& reason) {
    localization_motion_active_=false;
    {std::lock_guard<std::mutex> lock(approval_mutex_);approval_pending_=false;approval_operation_.clear();}
    result->message=reason;
    RCLCPP_INFO(get_logger(),"[RELOCALIZE CUT] plan=%s success=%d moved=%d: %s",
        result->plan_id.c_str(),result->success,result->motion_started,reason.c_str());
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
    TaskState state;
    if(!taskPermitsExecution(&state) || !localBaselineMatches(result->local_context,state))
      throw std::runtime_error("Local station parent reference/scene is stale");
    if(process_enabled_ && !recoveryHardwareReady()) throw std::runtime_error("Relocalization requires torch OFF and height HOME");
    {
      std::lock_guard<std::mutex> lock(stop_mutex_);
      if(stop_generation_.load()!=generation || escape_busy_ || handle->is_canceling())
        throw std::runtime_error("New stop arrived during relocalization admission");
      cut_stop_requested_=false;
    }
    const auto canceled=[&] {
      TaskState live;
      return handle->is_canceling() || escape_busy_.load() || stop_generation_.load()!=generation ||
          !taskPermitsExecution(&live) || !localBaselineMatches(stored.station->context,live) ||
          (process_enabled_ && !recoveryHardwareReady());
    };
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
    for(;;) {
      if(canceled() || !rclcpp::ok()) throw std::runtime_error("Station approval canceled/invalidated");
      std::unique_lock<std::mutex> lock(approval_mutex_);
      if(motion_rejected_) {result->approval_rejected=true;throw std::runtime_error("Operator rejected pre-cut station transit");}
      if(motion_approved_) {approval_pending_=false;approval_operation_.clear();break;}
      approval_cv_.wait_for(lock,50ms);
    }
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
    stored.localization_started=true;result->motion_started=true;
    execution_state_=state;localization_motion_active_=true;
    const auto motion=move_group_->execute(stored.station->to_station);
    localization_motion_active_=false;
    if(!motion || canceled()) throw std::runtime_error("Pre-cut station motion interrupted");
    if(!waitForRobotStationary(3s,300ms)) throw std::runtime_error("Station stop not confirmed");
    feedback->stage="acquiring local workpiece measurement";handle->publish_feedback(feedback);
    const auto reference=latestWorkpieceReference();
    if(!reference || workpiece::referenceId(*reference)!=state.scene_id)
      throw std::runtime_error("Reference changed before local acquisition");
    auto context=relocalizer_->measure(*stored.station,*reference,stored.geometry,canceled);
    stored.local_context=context;
    result->local_context=context;
    local_context_pub_->publish(context);
    feedback->stage="adapting cut in private scene";handle->publish_feedback(feedback);
    parent=scene();
    const auto adjusted=relocalizer_->adapt(stored.executable.cuts.front(),context,parent,canceled);
    if(canceled()) throw std::runtime_error("Local adaptation canceled/invalidated");
    // Store the measured context even if later steps fail: recovery must not
    // unknowingly use only the nominal workpiece near the tool.
    stored.local_context=context;
    const std::string id="cut_local_"+std::to_string(now().nanoseconds())+"_"+std::to_string(++next_plan_);
    StoredPlan adapted=stored;
    adapted.executable.plan_id=id;adapted.executable.cuts={adjusted};
    adapted.local_context=context;
    adapted.consumed=false;adapted.superseded=false;
    stored.superseded=true;
    // No use of the old reference after unordered_map insertion.
    stored_plans_.emplace(id,std::move(adapted));
    result->plan_id=id;result->local_context=context;result->success=true;
    CutRelocalizer::Plan home;home.start_state_=context.home_start;home.trajectory_=context.home_trajectory;
    publish({adjusted.transit_in,adjusted.process.approach,adjusted.process.cut,adjusted.process.retract,*adjusted.transit_out,home});
    finish("Local plan stored; global scene unchanged. Adjusted cut awaits its own approval");
  } catch(const std::exception& error) {
    if(localization_motion_active_) requestCutStop();
    finish(error.what());
  }
}
} // namespace hb_robot_skills
