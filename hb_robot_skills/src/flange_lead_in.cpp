#include "hb_robot_skills/cut_profile_server.hpp"
#include "hb_robot_skills/motion/flange_tail.hpp"
#include "hb_robot_skills/motion/checked_joint_path.hpp"

namespace hb_robot_skills {
using namespace std::chrono_literals;
void CutProfileServer::prepareFlangeLeadIns(StoredPlan& stored) {
  auto candidate=stored.executable;bool changed=false;
  for(auto& cut:candidate.cuts) {
    const auto feature=std::find_if(stored.geometry.cut_features.begin(),stored.geometry.cut_features.end(),
        [&](const auto& f){return f.name==cut.name;});
    if(feature==stored.geometry.cut_features.end()) throw std::runtime_error("flange_entry_feature_missing");
    std::optional<std::pair<double,double>> residual_interval;
    if(stored.intervals.size()==1 && stored.intervals.front().segment_id==cut.name)
      residual_interval=std::make_pair(stored.intervals.front().s0,stored.intervals.front().s1);
    changed=motion::addCutEntry(cut,feature->type,move_group_->getRobotModel(),planning_group_,plasma_link_,
        transit_velocity_scaling_,transit_acceleration_scaling_,residual_interval) || changed;
  }
  planning_scene::PlanningScenePtr scene;
  {planning_scene_monitor::LockedPlanningSceneRO locked(planning_scene_monitor_);
    if(!locked) throw std::runtime_error("flange_entry_scene_missing");
    scene=locked->diff();scene->decoupleParent();}
  if(cutContextReady(stored.local_context)) scene=localCutScene(scene,stored.local_context);
  if(!prepareCuttingScene(scene)) throw std::runtime_error("flange_entry_scene_normalization");
  for(auto& cut:candidate.cuts) {
    const auto feature=std::find_if(stored.geometry.cut_features.begin(),stored.geometry.cut_features.end(),
        [&](const auto& f){return f.name==cut.name;});
    const auto model=move_group_->getRobotModel();const auto* jmg=model->getJointModelGroup(planning_group_);
    // Retained residuals explicitly identify whether their terminal side is a
    // real feature boundary. Other partial plans are not extended implicitly.
    const bool full=stored.intervals.empty() || std::all_of(stored.intervals.begin(),stored.intervals.end(),
        [](const auto& i){return i.s0<=1e-8 && i.s1>=1.-1e-8;});
    const bool eligible=cut.flange_tail_eligible && (full || stored.retained_residual);
    const bool added=motion::addFlangeTail(cut,feature->type,eligible,model,planning_group_,plasma_link_,
        transit_velocity_scaling_,transit_acceleration_scaling_,[&](auto& state,const auto& target) {
            if(!rclcpp::ok() || cut_stop_requested_ || escape_busy_) throw std::runtime_error("flange_tail_planning_canceled");
            return state.setFromIK(jmg,target,plasma_link_,.05);
        });
    changed=added || changed;
    if(added) RCLCPP_INFO(get_logger(),"[FLANGE TAIL PLAN] feature=%s extension_mm=%.3f points=%zu return=exact_saved_endpoint retract=retained approval=required",
        cut.name.c_str(),1000*cut.parameters.flange_lead_out_m,cut.flange_tail->trajectory_.joint_trajectory.points.size());
  }
  if(!changed) return;
  for(const auto& cut:candidate.cuts) for(const auto* path:{&cut.process.approach,&cut.process.cut,
      cut.flange_reentry_forward ? &*cut.flange_reentry_forward : &cut.process.cut,
      cut.flange_tail ? &*cut.flange_tail : &cut.process.cut,
      cut.flange_tail_return ? &*cut.flange_tail_return : &cut.process.cut}) {
    std::string reason;
    if(!motion::checkedJointPath(path->trajectory_,scene,planning_group_,reason))
      throw std::runtime_error("flange_entry_validation: "+reason);
  }
  stored.executable=std::move(candidate);
  moveit_msgs::msg::DisplayTrajectory preview;preview.model_id=move_group_->getRobotModel()->getName();
  preview.trajectory_start=stored.executable.cuts.front().transit_in.start_state_;
  for(const auto& cut:stored.executable.cuts) {
    for(const auto* path:{&cut.transit_in,&cut.process.approach,&cut.process.cut})
      preview.trajectory.push_back(path->trajectory_);
    if(cut.flange_tail) preview.trajectory.push_back(cut.flange_tail->trajectory_);
    if(cut.flange_tail_return) preview.trajectory.push_back(cut.flange_tail_return->trajectory_);
    preview.trajectory.push_back(cut.process.retract.trajectory_);
    if(cut.transit_out&&!cut.retain_residual_exit) preview.trajectory.push_back(cut.transit_out->trajectory_);
    if(cut.residual_arc_retry) RCLCPP_WARN(get_logger(),
        "[RECUT RETRY PLAN] feature=%s plan=%s entry_policy=%s inboard_mm=%.3f back_cut_mm=%.3f reentry_mm=%.3f retry_available=%d max_retries=1; approval covers entry and single forward-only retry on retained path, checked torch-OFF exit on exhaustion; next interval requires approval",
        cut.name.c_str(),stored.executable.plan_id.c_str(),cut.applied_flange_lead_in_m>0?"full_flange_inboard":"residual_forward_only",
        1000*cut.applied_flange_lead_in_m,1000*cut.applied_flange_back_cut_m,1000*cut.applied_flange_reentry_m,
        int(cut.flange_reentry_forward.has_value()));
    else if(cut.canonical_process) RCLCPP_WARN(get_logger(),
        "[FLANGE ENTRY] feature=%s plan=%s inboard_mm=%.3f back_cut_mm=%.3f reentry_mm=%.3f retry_available=%d max_retries=1; approval covers initial pierce/back-cut and conditional forward-only re-entry; inspection follows sequence",
        cut.name.c_str(),stored.executable.plan_id.c_str(),1000*cut.applied_flange_lead_in_m,
        1000*cut.applied_flange_back_cut_m,1000*cut.applied_flange_reentry_m,int(cut.flange_reentry_forward.has_value()));
  }
  display_traj_pub_->publish(preview);
  if(local_cut_trajectory_pub_) local_cut_trajectory_pub_->publish(preview);
}


void CutProfileServer::stopFlangeBacktrack() {
  if(flange_entry_interrupted_.exchange(true)) return;
  height_phase_.store(HeightPhase::ENTRY_STOP);
  if(flange_tail_active_) RCLCPP_WARN(get_logger(),"[FLANGE TAIL STOP] terminal tail transfer lost; stopping arm/output, then checked return to saved endpoint; edge clearance NOT verified");
  else RCLCPP_WARN(get_logger(),"[PROCESS ARC STOP] scope=%s transfer lost/not established; stopping arm and output before bounded recovery; watchdogs remain active",residual_arc_active_?"recut_interval":"flange_back_cut");
  if(torch_controller_) torch_controller_->requestOutputOff();
  stopHeightAsync();
  if(move_group_) move_group_->stop();
}

bool CutProfileServer::prepareFlangeReentry(motion::ExecutableCut& cut,const std::string& plan_id,
    const std::shared_ptr<GoalHandleCutProfile>& goal,bool tail_return,bool residual_exit) {
  // Never clear a cut stop, a TaskState latch or a generic torch fault here.
  const auto generation=stop_generation_.load();
  const auto session=height_cycle_session_.load();
  const bool own_height_stop=height_stop_sent_.load();
  bool allow_arc_fault=true;
  const auto invalid=[&] {
    const auto task=taskStateFreshness();const auto h=heightSnapshot();
    if(!rclcpp::ok() || goal->is_canceling() || cut_stop_requested_ || escape_busy_ ||
        stop_generation_.load()!=generation || !task.fresh ||
        !hb_robot::recovery::geometryPermitted(task.state) ||
        !hb_robot::recovery::sameVersions(task.state,execution_state_) ||
        task.state.scene_id!=execution_state_.scene_id ||
        task.state.cut_environment_id!=execution_state_.cut_environment_id ||
        !heightCommunicationValid(h) || h.session!=session ||
        (h.fault && !(allow_arc_fault && h.state=="FAULT" &&
            (h.fault==9 || (h.fault==4 && cut.residual_arc_retry) || (h.fault==1 && own_height_stop)))) ||
        !torch_controller_ || !torch_controller_->hasFreshIO() || torch_controller_->hasFault()) return true;
    const auto io=torch_controller_->snapshot();
    return io.command_on || io.output_on!=std::optional<bool>(false) ||
        io.transfer_detected!=std::optional<bool>(false);
  };
  try {
    if(tail_return ? (!cut.flange_tail || !cut.flange_tail_return) :
        (!cut.flange_reentry_forward || !cut.canonical_process ||
         (!cut.residual_arc_retry && !cut.flange_backtrack) || !flange_entry_interrupted_))
      throw std::runtime_error("flange_connection_not_prepared");
    if(invalid() || !waitForRobotStationary(3000ms,300ms) || invalid())
      throw std::runtime_error("stop_or_supervision_not_confirmed");
    // Cut already requested output OFF and awaited the same shutdown handshake.
    // Only the specific firmware arc-loss state may be reset automatically.
    height_phase_.store(HeightPhase::IDLE);
    height_tracking_expected_.store(false);
    const auto stop_deadline=HeightClock::now()+1500ms;
    while(!rearmHeightStop()) {
      if(invalid() || HeightClock::now()>=stop_deadline) throw std::runtime_error("height_stop_reply_pending");
      std::this_thread::sleep_for(20ms);
    }
    // The STOP reply and its status publication are separate messages. Await
    // stopped feedback within the same bound, rather than rejecting the last
    // pre-STOP TRACK sample immediately after the reply.
    auto before=heightSnapshot();
    while(before.active_id || before.tracking) {
      if(invalid() || HeightClock::now()>=stop_deadline) throw std::runtime_error("height_stop_feedback_pending");
      std::this_thread::sleep_for(20ms);before=heightSnapshot();
    }
    if(invalid() || !before.referenced ||
        (before.fault!=0 && before.fault!=9 && !(before.fault==4 && cut.residual_arc_retry) && !(before.fault==1 && own_height_stop)))
      throw std::runtime_error("height_not_stopped_or_unrelated_fault");
    if(before.fault==9 || (before.fault==4 && cut.residual_arc_retry) || (before.fault==1 && own_height_stop)) {
      if(before.state!="FAULT") throw std::runtime_error("unexpected_height_fault_state");
      uint32_t id=0;
      if(!requestHeightCommand(height_reset_client_,invalid,id)) throw std::runtime_error("height_reset_request");
      const auto ack=HeightClock::now(),deadline=ack+2s;
      bool reset=false;
      while(HeightClock::now()<deadline && !invalid()) {
        const auto h=heightSnapshot();
        if(h.received>ack && h.state=="UNKNOWN" && !h.fault && !h.referenced && !h.active_id && !h.tracking) {
          reset=true;break;
        }
        std::this_thread::sleep_for(20ms);
      }
      if(!reset) throw std::runtime_error("height_reset_feedback");
    }
    allow_arc_fault=false;
    if(!returnHeightHomeAndWait(invalid) || invalid()) throw std::runtime_error("height_home_not_confirmed");
    height_phase_.store(HeightPhase::RETURN); // Monitor height throughout the torch-OFF connection.
    // Height is now HOME. Only a short connection onto the already checked
    // canonical LIN is reconstructed; no new IK branch or free-space planner.
    const auto actual=move_group_->getCurrentState(.5);
    if(!actual || invalid()) throw std::runtime_error("robot_state_unavailable");
    auto connection=cut.residual_arc_retry && !tail_return ?
        motion::residualArcConnection(cut,*actual,move_group_->getRobotModel(),
            planning_group_,plasma_link_,transit_velocity_scaling_,transit_acceleration_scaling_,residual_exit) : tail_return ?
        motion::flangeTailReturnConnection(cut,*actual,move_group_->getRobotModel(),
            planning_group_,plasma_link_,transit_velocity_scaling_,transit_acceleration_scaling_) :
        motion::flangeReentryConnection(cut,*actual,move_group_->getRobotModel(),
            planning_group_,plasma_link_,transit_velocity_scaling_,transit_acceleration_scaling_);
    planning_scene::PlanningScenePtr scene;
    {planning_scene_monitor::LockedPlanningSceneRO locked(planning_scene_monitor_);
      if(!locked) throw std::runtime_error("scene_missing");
      scene=locked->diff();scene->decoupleParent();}
    const auto found=stored_plans_.find(plan_id);
    if(found==stored_plans_.end()) throw std::runtime_error("stored_plan_missing");
    if(cutContextReady(found->second.local_context)) scene=localCutScene(scene,found->second.local_context);
    if(!prepareCuttingScene(scene)) throw std::runtime_error("scene_normalization");
    std::string reason;
    if(!motion::checkedJointPath(connection.trajectory_,scene,planning_group_,reason) ||
        !motion::checkedJointPath((tail_return||residual_exit)?cut.process.retract.trajectory_:cut.flange_reentry_forward->trajectory_,scene,planning_group_,reason))
      throw std::runtime_error("collision_or_bounds: "+reason);
    if(invalid() || !heightAtHomeAndReady()) throw std::runtime_error("reentry_admission_changed");
    if(cut.residual_arc_retry && !tail_return) RCLCPP_WARN(get_logger(),
        "[RECUT ARC RECOVERY] feature=%s plan=%s phase=%s first_inboard_mm=%.3f extra_inboard_mm=%.3f reentry_from_interval_start_mm=%.3f torch=OFF height=HOME path=retained checked=1 inspection_between_attempts=0",
        cut.name.c_str(),plan_id.c_str(),residual_exit?"exhausted_exit":"single_reentry",1000*cut.applied_flange_lead_in_m,
        1000*cut.parameters.flange_retry_extra_inboard_m,1000*cut.applied_flange_reentry_m);
    else if(tail_return) RCLCPP_INFO(get_logger(),"[FLANGE TAIL RETURN] feature=%s plan=%s torch=OFF height=HOME destination=saved_endpoint retract=retained",cut.name.c_str(),plan_id.c_str());
    else RCLCPP_WARN(get_logger(),
        "[FLANGE ENTRY REENTRY] feature=%s plan=%s retry=1/1 first_inboard_mm=%.3f extra_mm=%.3f reentry_mm=%.3f sequence=height_home,torch_off_connection,pierce,forward_only inspection_between_attempts=0",
        cut.name.c_str(),plan_id.c_str(),1000*cut.applied_flange_lead_in_m,
        1000*cut.parameters.flange_retry_extra_inboard_m,1000*cut.applied_flange_reentry_m);
    // Reuse the existing torch-OFF motion guard throughout the connection:
    // fresh IO, transfer/output low, height HOME, TaskState and version checks.
    struct RecoveryMotionGuard {
      std::atomic<bool>& active;bool previous;
      explicit RecoveryMotionGuard(std::atomic<bool>& flag):active(flag),previous(flag.exchange(true)){}
      ~RecoveryMotionGuard(){active.store(previous);}
    } recovery_guard(recovery_motion_active_);
    if(recovery_guard.previous) throw std::runtime_error("recovery_motion_already_active");
    if(executeMotion(connection,goal,cut.name+(residual_exit ? ": unresolved recut exit (torch OFF, height HOME)" : tail_return ? ": tail return (torch OFF, height HOME)" : ": entry retry connection (torch OFF, height HOME)"))!=MotionOutcome::SUCCESS || invalid())
      throw std::runtime_error("reentry_connection_failed");
    return true;
  } catch(const std::exception& e) {
    RCLCPP_ERROR(get_logger(),"[FLANGE CONNECTION REJECTED] feature=%s mode=%s predicate=%s; normal recovery required",cut.name.c_str(),tail_return?"tail_return":"entry_retry",e.what());
    torch_controller_->emergencyShutdown(std::string("flange entry retry failed: ")+e.what());
    stopHeightAsync();return false;
  }
}
} // namespace hb_robot_skills
