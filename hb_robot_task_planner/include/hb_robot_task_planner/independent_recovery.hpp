#pragma once
// Included after Context and registerAction in bt_executor.cpp.

inline std::string recoveryIntervalSummary(const std::vector<recovery::Interval>& intervals) {
  std::ostringstream out;
  out.setf(std::ios::fixed);out.precision(6);
  for(std::size_t i=0;i<intervals.size();++i) {
    if(i) out << ", ";
    const auto& interval=intervals[i];
    out << interval.segment_id << ":[" << interval.s0 << ',' << interval.s1 << ']';
  }
  return intervals.empty()?"none":out.str();
}

inline const char* recoveryVerdictName(uint8_t status) {
  switch(status) {
    case recovery::State::KERF_ACCEPTED: return "KERF_ACCEPTED";
    case recovery::State::RECUT_REQUIRED: return "RECUT_REQUIRED";
    case recovery::State::VERIFIED: return "VERIFIED";
    case recovery::State::RESIDUAL_MATERIAL: return "RESIDUAL_MATERIAL";
    case recovery::State::INCONCLUSIVE: return "INCONCLUSIVE";
    case recovery::State::INVALID_OBSERVATION: return "INVALID_OBSERVATION";
    default: return "UNKNOWN";
  }
}

// Attempts are history, not exclusions. Prefer a residual with fewer previous
// overlapping attempts, but allow every interval supported by fresh evidence.
inline std::optional<recovery::Interval> selectRecutInterval(
    const std::vector<recovery::Interval>& residuals,
    const std::vector<recovery::Interval>& attempted) {
  const auto intervals=recovery::repairIntervals(residuals);
  if(intervals.empty()) return std::nullopt;
  const auto count=[&](const auto& interval) {
    return std::count_if(attempted.begin(),attempted.end(),
        [&](const auto& old){return recovery::overlaps(interval,old);});
  };
  return *std::min_element(intervals.begin(),intervals.end(),
      [&](const auto& a,const auto& b){return count(a)<count(b);});
}

inline bool knownInterruptedFeature(const std::shared_ptr<Context>& context) {
  using Status = Context::FeaturePlanEntry::Status;
  if (!context->independent_batch || !context->batch_interrupted ||
      context->interrupted_plan_id.empty() || context->interrupted_feature_id.empty()) return false;
  const auto ledger = context->feature_recovery.find(context->interrupted_feature_id);
  return ledger != context->feature_recovery.end() && ledger->second.interrupted &&
      !ledger->second.original_plan_id.empty() &&
      std::any_of(context->feature_plans.begin(), context->feature_plans.end(), [&](const auto& e) {
        return e.feature_id == context->interrupted_feature_id && e.status == Status::Interrupted;
      });
}

inline bool featureReadyForInspection(const std::shared_ptr<Context>& context) {
  using Status = Context::FeaturePlanEntry::Status;
  const auto ledger = context->feature_recovery.find(context->recovery_feature);
  if (context->batch_interrupted || ledger == context->feature_recovery.end() || ledger->second.interrupted)
    return false;
  return std::any_of(context->feature_plans.begin(), context->feature_plans.end(), [&](const auto& e) {
    return e.feature_id == context->recovery_feature &&
        (e.status == Status::Completed || e.status == Status::RecoveredPendingInspection);
  });
}

inline bool applyRecoveryResult(const std::shared_ptr<Context>& context,const RecoverCut::Result& result) {
  context->recovery_home_reached=false;context->recovery_station_reached=false;
  if(!context->recovery_admitted || !result.success || result.interrupted || result.pose_revalidation_required ||
      result.home_reached==result.station_reached || !knownInterruptedFeature(context)) return false;
  if(result.station_reached) {
    const auto local=context->local_contexts.find(context->interrupted_feature_id);
    const auto& feature=context->feature_recovery.at(context->interrupted_feature_id);
    if(local==context->local_contexts.end() ||
        (!feature.localization_interrupted && (!feature.original_executed || !(local->second.localized || local->second.nominal_fallback_approved))) ||
        (feature.localization_interrupted && (feature.localization_source_plan.empty() ||
            local->second.source_plan_id!=feature.localization_source_plan)) ||
        result.local_context_id.empty() || result.local_context_id!=local->second.context_id ||
        local->second.feature_id!=context->interrupted_feature_id || local->second.cut_id!=context->cut_id)
      return false;
    context->recovery_station_reached=true;
  } else context->recovery_home_reached=true;
  return true;
}

inline bool markFeatureRecovered(const std::shared_ptr<Context>& context) {
  if (!context->recovery_admitted ||
      !(context->recovery_home_reached || context->recovery_station_reached) || !knownInterruptedFeature(context))
    return false;
  for (auto& entry : context->feature_plans) {
    if (entry.feature_id != context->interrupted_feature_id) continue;
    auto& feature = context->feature_recovery.at(entry.feature_id);
    const bool before_cut=feature.localization_interrupted && !feature.original_executed;
    if(before_cut && feature.localization_source_plan.empty()) return false;
    entry.status = Context::FeaturePlanEntry::Status::RecoveredPendingInspection;
    entry.message = "Recovery motion completed; cut outcome awaits inspection";
    if(before_cut) {
      entry.message=context->recovery_station_reached ?
          "Pre-cut motion recovered at saved station; fresh relocalization required" :
          "Pre-cut motion recovered at home; no cut was executed";
      entry.status=feature.localization_rejected ? Context::FeaturePlanEntry::Status::Rejected : Context::FeaturePlanEntry::Status::Ready;
      entry.plan_id=feature.localization_source_plan;
      feature.original_plan_id=entry.plan_id;
      feature.local_context_id.clear();
      context->local_contexts.erase(entry.feature_id);
      context->precut_recovered=true;
      context->execution_uncertain=false;
    }
    feature.localization_interrupted=false;feature.localization_rejected=false;
    if(!before_cut) restoreExecutedInspectionContext(context,entry.feature_id);
    if(!before_cut && feature.residual_batch_active) {
      // Physical recovery succeeded. Preserve other intervals; this interrupted
      // attempt remains unresolved and must not be silently replayed.
      feature.consumeResidual(true);
      entry.message="Residual recovery completed; resume remaining approved-per-interval batch before inspection";
      context->execution_uncertain=false;
    }
    feature.interrupted = false;
    feature.evidence = recovery::Evidence{};
    feature.verdict = {};
    context->recovery_feature = entry.feature_id;
    // Original lineage, motion epoch and write-ahead attempt history survive.
    context->batch_interrupted = false;
    context->recovery_home_reached = false;context->recovery_station_reached=false;
    context->interrupted_plan_id.clear();
    context->interrupted_feature_id.clear();
    context->plan_id.clear();
    context->preparing_candidate = false;
    return true;
  }
  return false;
}

inline bool hasDeferredFeatures(const std::shared_ptr<Context>& context) {
  return std::any_of(context->feature_plans.begin(),context->feature_plans.end(),[](const auto& e) {
    return e.status==Context::FeaturePlanEntry::Status::Deferred;
  });
}

inline bool hasRejectedFeatures(const std::shared_ptr<Context>& context) {
  return std::any_of(context->feature_plans.begin(),context->feature_plans.end(),[](const auto& e) {
    return e.status==Context::FeaturePlanEntry::Status::Rejected;
  });
}

// Tick-thread only. Reset control flow, never physical history or authorization.
inline bool advanceRejectedRecoveryFeature(const std::shared_ptr<Context>& context) {
  using Status=Context::FeaturePlanEntry::Status;
  if (!context->independent_batch || context->batch_interrupted || context->execution_uncertain ||
      !context->plan_id.empty() || !context->cancellation_waiters.empty()) return false;
  const auto entry=std::find_if(context->feature_plans.begin(),context->feature_plans.end(),
      [&](const auto& e){return e.feature_id==context->recovery_feature;});
  const auto ledger=context->feature_recovery.find(context->recovery_feature);
  if (entry==context->feature_plans.end() || entry->status!=Status::Rejected ||
      ledger==context->feature_recovery.end() || ledger->second.original_executed ||
      ledger->second.interrupted || ledger->second.last_motion_epoch!=0) return false;
  context->recovery_feature.clear();
  context->last_error.clear();
  return true;
}

inline bool allActiveFeaturesVerified(const std::shared_ptr<Context>& context,bool operational=false) {
  const auto state=context->snapshot();
  if(context->required_segments.empty()) return false;
  for(const auto& name:context->required_segments) {
    const auto entry=std::find_if(context->feature_plans.begin(),context->feature_plans.end(),
        [&](const auto& e){return e.feature_id==name;});
    if(entry!=context->feature_plans.end() &&
       (entry->status==Context::FeaturePlanEntry::Status::Deferred ||
        entry->status==Context::FeaturePlanEntry::Status::Rejected))
      continue;
    const auto it=context->feature_recovery.find(name);
    if(it==context->feature_recovery.end() || !(operational?it->second.accepted(state,context->cut_id,name):it->second.verified(state,context->cut_id,name))) return false;
  }
  return true;
}

inline bool allActiveFeaturesAccepted(const std::shared_ptr<Context>& context) {
  return allActiveFeaturesVerified(context,true);
}
inline bool allFeaturesAccepted(const std::shared_ptr<Context>& context) {
  return !hasDeferredFeatures(context) && !hasRejectedFeatures(context) && allActiveFeaturesAccepted(context);
}
inline bool allFeaturesVerified(const std::shared_ptr<Context>& context) {
  return !hasDeferredFeatures(context) && !hasRejectedFeatures(context) && allActiveFeaturesVerified(context);
}

// Commit deferral only after the saved return action confirms global home.
// Deferral records an unresolved feature; it does not certify recovery or kerf.
inline bool deferInspectionFeature(const std::shared_ptr<Context>& context) {
  if (!context->independent_batch || !context->cancellation_waiters.empty() || !context->recovery_home_reached) return false;
  const auto target=context->batch_interrupted ? context->interrupted_feature_id : context->recovery_feature;
  if(target.empty()) return false;
  if(context->defer_home_pending && target!=context->defer_feature_id) return false;
  const auto it=std::find_if(context->feature_plans.begin(),context->feature_plans.end(),
      [&](const auto& e){return e.feature_id==target;});
  if (it==context->feature_plans.end() || it->status==Context::FeaturePlanEntry::Status::Deferred) return false;
  it->status=Context::FeaturePlanEntry::Status::Deferred;
  it->message="Operator deferred after confirmed stop; execution/recovery/inspection history remains unresolved";
  // Preserve every motion/evidence epoch and attempted interval. No verdict is invented.
  context->plan_id.clear();
  context->preparing_candidate=false;
  context->recovery_feature.clear();
  context->batch_interrupted=false;
  context->interrupted_plan_id.clear();context->interrupted_feature_id.clear();
  context->recovery_admitted=false;context->recovery_goal_sent=false;
  context->defer_home_pending=false;context->defer_feature_id.clear();context->defer_plan_id.clear();
  context->recovery_home_reached=false;context->recovery_station_reached=false;
  context->precut_recovered=false;context->admission_paused=false;
  // Physical containment is required by the caller. Deferral keeps the feature
  // unverified in its ledger; it must not leave a global uncertainty latch that
  // prevents every remaining, unexecuted feature from being admitted.
  context->execution_uncertain=false;
  return true;
}

inline bool canDeferSelectedFeature(const std::shared_ptr<Context>& context,
    const std::string& outcome,bool contained,bool cancel_requested,bool containment_pending) {
  const bool eligible=outcome=="NEEDS_INSPECTION" || outcome=="RECOVERY_REQUIRED" || outcome=="PAUSED";
  const auto target=context->batch_interrupted ? context->interrupted_feature_id : context->recovery_feature;
  return eligible && contained && !cancel_requested && !containment_pending &&
      context->cancellation_waiters.empty() && context->independent_batch && !target.empty();
}

inline bool selectRecoveryFeature(const std::shared_ptr<Context>& context) {
    using Status=Context::FeaturePlanEntry::Status;
    if(!context->independent_batch || context->batch_interrupted || !context->plan_id.empty())
      return false;
    const auto state=context->snapshot();
    auto choose=[&](auto& entry) {
      auto& f=context->feature_recovery.at(entry.feature_id);
      context->recovery_feature=entry.feature_id;
      if(entry.status==Status::Ready && !f.original_executed) {
        context->plan_id=entry.plan_id;entry.status=Status::Selected;
      }
      return true;
    };
    // Finish the selected feature, then originals, then recheck evidence made
    // historical by later executions. Every final verdict uses the live epoch.
    for(auto& entry:context->feature_plans)
      if(entry.feature_id==context->recovery_feature && (entry.status==Status::Completed || entry.status==Status::RecoveredPendingInspection) &&
         !context->feature_recovery.at(entry.feature_id).accepted(state,context->cut_id,entry.feature_id)) return choose(entry);
    for(auto& entry:context->feature_plans)
      if(entry.status==Status::RecoveredPendingInspection &&
         !context->feature_recovery.at(entry.feature_id).accepted(state,context->cut_id,entry.feature_id)) return choose(entry);
    for(auto& entry:context->feature_plans)
      if(entry.status==Status::Ready && !context->feature_recovery.at(entry.feature_id).original_executed)
        return choose(entry);
    for(auto& entry:context->feature_plans)
      if((entry.status==Status::Completed || entry.status==Status::RecoveredPendingInspection) && !context->feature_recovery.at(entry.feature_id).accepted(state,context->cut_id,entry.feature_id)) return choose(entry);
    context->last_error="Unplanned, rejected or interrupted features require operator recovery";
    return false;
}

template<class LegacyPlanGoal,class LegacyPlanResult,class LegacyExecuteGoal,class LegacyExecuteResult>
void installRecovery(BT::BehaviorTreeFactory& factory,const rclcpp::Node::SharedPtr& node,
    const std::shared_ptr<Context>& context,double standoff,double pos_tol,double ang_tol,
    LegacyPlanGoal old_plan_goal,LegacyPlanResult old_plan_result,
    LegacyExecuteGoal old_execute_goal,LegacyExecuteResult old_execute_result) {
  const double merge_gap=node->declare_parameter<double>("recut_merge_gap_m",.004);
  const bool local_residual_hold=node->declare_parameter<bool>("recut_local_hold",true);
  if(!std::isfinite(merge_gap)||merge_gap<0||merge_gap>.02)
    throw std::invalid_argument("recut_merge_gap_m must be in [0,0.02]");
  const auto active=[=]() -> recovery::FeatureRecoveryState* {
    const auto it=context->feature_recovery.find(context->recovery_feature);
    return it==context->feature_recovery.end()?nullptr:&it->second;
  };
  const auto verdict=[=]() {
    auto* f=active();
    if(f && f->evidence.local_context_id!=f->local_context_id) {
      recovery::Verdict invalid;invalid.reason="local_context_id_mismatch";return invalid;
    }
    return context->independent_batch?(f?recovery::evaluateFeature(f->evidence,context->snapshot(),
      context->cut_id,context->recovery_feature,f->last_motion_epoch):recovery::Verdict{}):
      recovery::evaluate(context->evidence,context->snapshot(),context->cut_id);
  };
  const auto condition=[&](const std::string& name,auto predicate) {
    factory.registerSimpleCondition(name,[predicate](BT::TreeNode&) {
      return predicate()?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
    });
  };
  // Reactive ticks may revisit this condition. Log each new observation/verdict
  // once, rather than adding logging load on every tick.
  const auto last_kerf_report=std::make_shared<std::string>();
  condition("ValidateKerf",[=] {
    context->verdict=verdict();
    if(auto* f=active()) f->verdict=context->verdict;
    const auto* f=active();
    const auto& evidence=(context->independent_batch && f)?f->evidence:context->evidence;
    const auto& v=context->verdict;
    const auto intervals=recovery::repairRequired(v.status)?
        recovery::repairIntervals(v.residuals):std::vector<recovery::Interval>{};
    const auto summary=recoveryIntervalSummary(intervals);
    const auto key=context->cut_id+"/"+context->recovery_feature+"/"+
        evidence.local_context_id+"/"+std::to_string(evidence.execution_version)+"/"+
        std::to_string(evidence.header.stamp.sec)+"/"+std::to_string(evidence.header.stamp.nanosec)+"/"+
        std::to_string(v.status)+"/"+summary+"/"+v.reason;
    if(*last_kerf_report!=key) {
      *last_kerf_report=key;
      if(evidence.use_kerf_support) {
        size_t kerf=0,no_support=0,unknown=0;
        for(const auto& id:evidence.identifications) for(const auto& bin:id.bins) {
          kerf+=bin.verdict==bin.KERF;no_support+=bin.verdict==bin.NO_SUPPORT;unknown+=bin.verdict==bin.UNKNOWN;
        }
        RCLCPP_INFO(node->get_logger(),
            "[KERF VERDICT] cut=%s feature=%s execution=%llu status=%s kerf_bins=%zu no_support_bins=%zu unknown_bins=%zu repair_intervals={%s} reason='%s' score_semantics=coverage_index through_thickness=NOT_ASSESSED",
            context->cut_id.c_str(),context->recovery_feature.c_str(),
            static_cast<unsigned long long>(evidence.execution_version),recoveryVerdictName(v.status),
            kerf,no_support,unknown,summary.c_str(),v.reason.c_str());
      } else
      RCLCPP_INFO(node->get_logger(),
          "[KERF VERDICT] cut=%s feature=%s execution=%llu status=%s observed=%.3f open=%.3f unknown=%.3f residual_bins=%zu repair_intervals={%s} reason='%s' confidence_semantics=rule_flag_not_probability",
          context->cut_id.c_str(),context->recovery_feature.c_str(),
          static_cast<unsigned long long>(evidence.execution_version),recoveryVerdictName(v.status),
          evidence.observed_fraction,evidence.open_fraction,evidence.unknown_fraction,
          v.residuals.size(),summary.c_str(),v.reason.c_str());
      for(const auto& interval:intervals)
        RCLCPP_INFO(node->get_logger(),
            "[KERF RESIDUAL] feature=%s s0=%.6f s1=%.6f span_pct=%.3f coordinates=original_feature",
            interval.segment_id.c_str(),interval.s0,interval.s1,100.0*(interval.s1-interval.s0));
    }
    // Only new, valid geometric evidence resolves an interrupted cut outcome.
    if (featureReadyForInspection(context) && !context->batch_interrupted &&
        (recovery::accepted(context->verdict.status) ||
         recovery::repairRequired(context->verdict.status)))
      context->execution_uncertain=false;
    return context->verdict.status!=recovery::State::INVALID_OBSERVATION;
  });
  condition("KerfAccepted",[=]{return recovery::accepted(verdict().status);});
  condition("AllActiveFeaturesAccepted",[=]{return allActiveFeaturesAccepted(context);});
  condition("AllFeaturesAccepted",[=]{return allFeaturesAccepted(context);});
  condition("KerfVerified",[=]{return verdict().status==recovery::State::VERIFIED;});
  condition("ResidualDetected",[=]{const auto* f=active();return f && f->residual_batch_active ?
      !f->residual_batch_pending.empty():recovery::repairRequired(verdict().status);});
  condition("KerfInconclusive",[=]{return verdict().status==recovery::State::INCONCLUSIVE;});
  condition("ResidualBatchActive",[=]{const auto* f=active();return f&&f->residual_batch_active;});
  condition("AllFeaturesVerified",[=]{return allFeaturesVerified(context);});
  condition("AllActiveFeaturesVerified",[=]{return allActiveFeaturesVerified(context);});
  condition("FeatureReadyForInspection",[=] {return featureReadyForInspection(context);});
  // Compatibility with older installed trees; use the same stricter semantics.
  condition("FeatureAlreadyExecuted",[=] {return featureReadyForInspection(context);});
  // A finite batch consumes every interval from one inspection before looking
  // again. Process retry exhaustion preserves an unresolved entry; real action
  // failures still contain. Each ExecuteRecut owns a separate approval.
  factory.registerBuilder<hb_robot_task_planner::ForEachPending>("ForEachResidualBatch",
    [=](const auto& name,const auto& config) {
      return std::make_unique<hb_robot_task_planner::ForEachPending>(name,config,[=] {
        if(const auto* f=active();f&&f->residual_batch_active) return true;
        if(!recovery::accepted(verdict().status)) return true;
        const auto* f=active();
        RCLCPP_INFO(node->get_logger(),
            "[RECUT LOOP] feature=%s complete=1 recut_attempts=%u remaining={none}",
            context->recovery_feature.c_str(),f?f->recut_attempts:0u);
        return false;
      });
  });
  factory.registerSimpleAction("BeginResidualBatch",[=](BT::TreeNode&) {
    auto* f=active();const auto v=verdict();
    if(f&&f->residual_batch_active) {
      RCLCPP_INFO(node->get_logger(),"[RECUT BATCH RESUME] feature=%s pending={%s} unresolved={%s}; next=%s",
          context->recovery_feature.c_str(),recoveryIntervalSummary(f->residual_batch_pending).c_str(),
          recoveryIntervalSummary(f->residual_batch_unresolved).c_str(),
          f->residual_batch_pending.empty()?"inspect_batch_all_intervals_attempted":
              "plan_next_residual_separate_approval_no_inspection_yet");
      return BT::NodeStatus::SUCCESS;
    }
    if(!f || !recovery::repairRequired(v.status)) return BT::NodeStatus::FAILURE;
    double length=0.;
    for(const auto& id:f->evidence.identifications) if(id.feature_id==context->recovery_feature) length=id.feature_length_m;
    f->residual_batch_pending=recovery::consolidateRepairs(v.residuals,length,merge_gap);
    f->residual_batch_sources=v.residuals;f->residual_batch_feature_length_m=length;
    RCLCPP_INFO(node->get_logger(),"[RECUT CONSOLIDATE] feature=%s raw_intervals=%zu execution_intervals=%zu length_mm=%.3f merge_gap_mm=%.3f evidence=unchanged",
        context->recovery_feature.c_str(),v.residuals.size(),f->residual_batch_pending.size(),length*1000,merge_gap*1000);
    f->residual_batch_unresolved.clear();f->residual_batch_active=true;
    RCLCPP_INFO(node->get_logger(),"[RECUT BATCH] feature=%s pending={%s} inspection=after_all_intervals each_interval_approval=required",
        context->recovery_feature.c_str(),recoveryIntervalSummary(f->residual_batch_pending).c_str());
    return f->residual_batch_pending.empty()?BT::NodeStatus::FAILURE:BT::NodeStatus::SUCCESS;
  });
  factory.registerBuilder<hb_robot_task_planner::ForEachPending>("ForEachResidual",
    [=](const auto& name,const auto& config) {
      return std::make_unique<hb_robot_task_planner::ForEachPending>(name,config,[=] {
        const auto* f=active();
        return !f || !f->residual_batch_active || !f->residual_batch_pending.empty();
      });
  });
  factory.registerBuilder<hb_robot_task_planner::ForEachPending>("ForEachRecoveryFeature",
    [=](const auto& name,const auto& config) {
      return std::make_unique<hb_robot_task_planner::ForEachPending>(name,config,[=] {
        return !allActiveFeaturesAccepted(context);
      },[=] {
        const auto feature=context->recovery_feature;
        if (!advanceRejectedRecoveryFeature(context)) return false;
        RCLCPP_INFO(node->get_logger(),
            "[CUT SKIP] feature=%s rejected before execution; advancing to next eligible feature",
            feature.c_str());
        return true;
    });
  });
  factory.registerSimpleAction("SelectRecoveryFeature",[=](BT::TreeNode&) {
    if(!selectRecoveryFeature(context)) return BT::NodeStatus::FAILURE;
    const auto& f=context->feature_recovery.at(context->recovery_feature);
    RCLCPP_INFO(node->get_logger(),
        "[CUT FEATURE SELECTED] feature=%s plan=%s original_executed=%d interrupted=%d; next motion requires its own approval",
        context->recovery_feature.c_str(),context->plan_id.empty()?f.original_plan_id.c_str():context->plan_id.c_str(),
        int(f.original_executed),int(f.interrupted));
    return BT::NodeStatus::SUCCESS;
  });

  registerAction<Kerf>(factory,"InspectKerf",node,"inspect_cut",[=](auto& goal) {
    const auto state=context->snapshot();
    auto* f=active();
    if(context->independent_batch && (!featureReadyForInspection(context) || !f))
      return context->rejectGoal("InspectKerf","feature_ready_for_inspection feature="+context->recovery_feature);
    if(f&&f->residual_batch_active&&!f->residual_batch_pending.empty())
      return context->rejectGoal("InspectKerf","unfinished_residual_batch pending={"+recoveryIntervalSummary(f->residual_batch_pending)+"}");
    if((context->independent_batch ? f->inspection_attempts : context->inspection_attempts)>=12)
      return context->rejectGoal("InspectKerf","inspection_attempt_limit");
    if(!context->admitGoal("InspectKerf")) return false;
    if(context->independent_batch) ++f->inspection_attempts;else ++context->inspection_attempts;
    inspectionGeometryForFeature(context,goal);
    if(!goal.source_plan_id.empty() && (goal.geometry_version!=state.geometry_version ||
        goal.pose_version!=state.pose_version))
      return context->rejectGoal("InspectKerf","executed_geometry_versions_changed plan="+goal.source_plan_id);
    goal.cut_id=context->cut_id;
    goal.required_segments=context->independent_batch?std::vector<std::string>{context->recovery_feature}:context->required_segments;
    goal.geometry_version=state.geometry_version;goal.pose_version=state.pose_version;
    goal.execution_version=state.execution_version; // Current observation epoch, not last feature motion.
    goal.samples_per_viewpoint=0;goal.camera_standoff=0.0; // Server acquisition parameters.
    RCLCPP_INFO(node->get_logger(),
        "[KERF PROJECTION SOURCE] feature=%s plan=%s motion_execution=%llu observation_execution=%llu context=%s attempted={%s} evidence_scope=full_feature",
        context->recovery_feature.c_str(),goal.source_plan_id.c_str(),
        static_cast<unsigned long long>(goal.source_execution_version),
        static_cast<unsigned long long>(goal.execution_version),goal.local_context.context_id.c_str(),
        recoveryIntervalSummary(goal.attempted_intervals).c_str());
    if(f) {
      if(f->residual_batch_active) RCLCPP_INFO(node->get_logger(),
          "[RECUT BATCH INSPECT] feature=%s unresolved_attempts={%s}; new inspection determines remaining support",
          context->recovery_feature.c_str(),recoveryIntervalSummary(f->residual_batch_unresolved).c_str());
      f->residual_batch_active=false;f->residual_batch_pending.clear();
      f->evidence=recovery::Evidence{};f->verdict={};
    }
    context->evidence=recovery::Evidence{};return true;
  },[=](const auto& result) {
    if(context->independent_batch) {if(auto* f=active()) f->evidence=result.evidence;else return false;}
    else context->evidence=result.evidence;
    return result.success;
  },context);

  registerAction<Cut>(factory,"PlanRecut",node,"cut_profile",[=](auto& goal) {
    if(!context->independent_batch) return old_plan_goal(goal,true);
    auto* f=active();const auto state=context->snapshot();
    if(!featureReadyForInspection(context) || !f || f->original_plan_id.empty() ||
       !f->residual_batch_active || f->residual_batch_pending.empty() || !context->authorized(state) ||
       !context->captured_scene ||
       !recovery::sameVersions(state,*context->captured_scene) ||
       state.cut_environment_id!=context->captured_scene->cut_environment_id) return false;
    const auto it=selectRecutInterval(f->residual_batch_pending,f->attempted);
    if(!it) {context->last_error="No residual interval in current evidence";return false;}
    const auto previous=std::count_if(f->attempted.begin(),f->attempted.end(),
        [&](const auto& used){return recovery::overlaps(*it,used);});
    RCLCPP_INFO(node->get_logger(),
        "[RECUT LOOP] feature=%s next_attempt=%u remaining={%s} selected=[%.6f,%.6f] approval=required_after_planning",
        context->recovery_feature.c_str(),f->recut_attempts+1,
        recoveryIntervalSummary(f->residual_batch_pending).c_str(),it->s0,it->s1);
    RCLCPP_INFO(node->get_logger(),
        "[RECUT PERMISSION] feature=%s s0=%.6f s1=%.6f overlapping_attempts=%zu allowed=1 policy=fresh_plan_and_approval history={%s}",
        it->segment_id.c_str(),it->s0,it->s1,static_cast<std::size_t>(previous),
        recoveryIntervalSummary(f->attempted).c_str());
    f->planned_interval=*it;f->recut_plan_id.clear();
    goal.execute=false;goal.cut_id=context->cut_id;goal.parent_plan_id=f->original_plan_id;goal.intervals={*it};
    goal.retain_residual_exit=local_residual_hold&&f->residual_batch_pending.size()>1;
    goal.geometry_version=state.geometry_version;goal.pose_version=state.pose_version;goal.scene_version=state.scene_version;
    goal.standoff=static_cast<float>(standoff);goal.pos_tol=static_cast<float>(pos_tol);goal.ang_tol=static_cast<float>(ang_tol);
    RCLCPP_INFO(node->get_logger(),
        "[RECUT SELECT] cut=%s parent=%s feature=%s s0=%.6f s1=%.6f span_pct=%.3f next_attempt=%u",
        context->cut_id.c_str(),goal.parent_plan_id.c_str(),it->segment_id.c_str(),
        it->s0,it->s1,100.0*(it->s1-it->s0),f->recut_attempts+1);
    context->requested_plan_state=state;context->preparing_candidate=true;return true;
  },[=](const auto& result) {
    if(!context->independent_batch) return old_plan_result(result);
    auto* f=active();
    if(!f || !result.success || result.executed || result.cut_id!=context->cut_id ||
       result.parent_plan_id!=f->original_plan_id || result.feature_plans.size()!=1 ||
       !context->planMatches(context->snapshot())) return false;
    const auto& plan=result.feature_plans.front();
    if(plan.feature_id!=context->recovery_feature || plan.status!=hb_robot_interfaces::msg::CutFeaturePlan::READY || plan.plan_id.empty()) return false;
    if(plan.relocalize_cut!=context->relocalize_cut) {context->last_error="Recut relocalization configuration mismatch";return false;}
    if(plan.relocalize_cut) context->local_required_plans.insert(plan.plan_id);
    f->recut_plan_id=plan.plan_id;context->plan_id=plan.plan_id;
    RCLCPP_INFO(node->get_logger(),
        "[RECUT PLANNED] plan=%s parent=%s feature=%s s0=%.6f s1=%.6f relocalize=%d",
        plan.plan_id.c_str(),f->original_plan_id.c_str(),f->planned_interval.segment_id.c_str(),
        f->planned_interval.s0,f->planned_interval.s1,plan.relocalize_cut);
    return true;
  },context);

  registerAction<Cut>(factory,"ExecuteRecut",node,"cut_profile",[=](auto& goal) {
    if(!context->independent_batch) return old_execute_goal(goal);
    auto* f=active();const auto state=context->snapshot();
    if(!featureReadyForInspection(context) || !f || f->recut_plan_id.empty() || !context->authorized(state) ||
       !context->planMatches(state) || !context->captured_scene ||
       state.cut_environment_id!=context->captured_scene->cut_environment_id) return false;
    goal.execute=true;goal.plan_id=f->recut_plan_id;goal.cut_id=context->cut_id;
    rememberInspectionGeometry(context,goal.plan_id,context->recovery_feature,{f->planned_interval});
    goal.standoff=static_cast<float>(standoff);goal.pos_tol=static_cast<float>(pos_tol);goal.ang_tol=static_cast<float>(ang_tol);
    f->attempted.push_back(f->planned_interval);++f->recut_attempts;
    RCLCPP_INFO(node->get_logger(),
        "[RECUT DISPATCH] plan=%s feature=%s s0=%.6f s1=%.6f attempt=%u reserved_before_execution=1",
        goal.plan_id.c_str(),f->planned_interval.segment_id.c_str(),
        f->planned_interval.s0,f->planned_interval.s1,f->recut_attempts);
    f->recut_plan_id.clear();f->evidence=recovery::Evidence{};f->verdict={};
    context->preparing_candidate=false;return true;
  },[=](const auto& result) {
    if(!context->independent_batch) return old_execute_result(result);
    auto* f=active();const auto submitted_plan=context->plan_id;context->plan_id.clear();
    if(!f) return false;
    RCLCPP_INFO(node->get_logger(),
        "[RECUT RESULT] plan=%s feature=%s s0=%.6f s1=%.6f success=%d executed=%d interrupted=%d completed_segments=%u execution=%llu",
        result.plan_id.c_str(),f->planned_interval.segment_id.c_str(),
        f->planned_interval.s0,f->planned_interval.s1,result.success,result.executed,
        result.interrupted,result.completed_segments,static_cast<unsigned long long>(result.execution_version));
    if (result.cut_id!=context->cut_id || result.plan_id!=submitted_plan) {
      context->execution_uncertain=true;context->batch_interrupted=true;
      context->last_error="Recut result identity mismatch; physical outcome unknown";
      return false;
    }
    commitInspectionGeometry(context,result);
    if(result.executed) f->last_motion_epoch=result.execution_version;
    f->interrupted=result.interrupted || (result.executed && (!result.success || result.completed_segments!=1));
    if(result.interrupted && !result.executed) {
      f->localization_interrupted=true;
      f->localization_source_plan=submitted_plan;
    }
    context->execution_uncertain=f->interrupted;context->batch_interrupted=f->interrupted;
    context->execution_version=result.execution_version;context->executed|=result.executed;
    if(f->interrupted) {
      context->interrupted_plan_id=result.plan_id;context->interrupted_feature_id=context->recovery_feature;
      for(auto& entry:context->feature_plans) if(entry.feature_id==context->recovery_feature)
        entry.status=Context::FeaturePlanEntry::Status::Interrupted;
    }
    const bool skipped=result.approval_rejected&&!result.executed&&!result.interrupted;
    const bool completed=skipped||(result.success && result.executed && !result.interrupted && result.completed_segments==1);
    if(completed) {
      const auto match=std::find_if(f->residual_batch_pending.begin(),f->residual_batch_pending.end(),
          [&](const auto& i){return i.segment_id==f->planned_interval.segment_id &&
              std::abs(i.s0-f->planned_interval.s0)<1e-9 && std::abs(i.s1-f->planned_interval.s1)<1e-9;});
      if(!f->residual_batch_active || match==f->residual_batch_pending.end()) {
        context->last_error="Recut result has no pending batch interval";return false;
      }
      if(result.process_retry_exhausted||skipped) f->residual_batch_unresolved.push_back(*match);
      f->residual_batch_pending.erase(match);
      RCLCPP_INFO(node->get_logger(),"[RECUT BATCH ADVANCE] feature=%s attempted=[%.6f,%.6f] process=%s remaining={%s} unresolved={%s} next=%s approval=required",
          context->recovery_feature.c_str(),f->planned_interval.s0,f->planned_interval.s1,
          skipped?"OPERATOR_SKIPPED_UNRESOLVED":result.process_retry_exhausted?"RETRY_EXHAUSTED_UNRESOLVED":"TRAVERSE_COMPLETED_NOT_VERIFIED",
          recoveryIntervalSummary(f->residual_batch_pending).c_str(),recoveryIntervalSummary(f->residual_batch_unresolved).c_str(),
          f->residual_batch_pending.empty()?"inspect_batch":"plan_next_residual");
    }
    return completed;
  },context);
}
