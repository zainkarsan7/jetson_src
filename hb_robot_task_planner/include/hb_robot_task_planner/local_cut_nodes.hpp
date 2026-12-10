#pragma once
// Included after Context and the asynchronous action adapter.
// Called after cancellation results have drained and physical containment was
// confirmed. A goal-builder failure or a pause between actions can leave the
// robot at the station even though ExecuteCut never produced a result.
inline bool markPendingLocalMotionInterrupted(const std::shared_ptr<Context>& context) {
  if(context->batch_interrupted || context->plan_id.empty() ||
      !context->localized_plans.count(context->plan_id)) return false;
  const auto measured=context->local_contexts.find(context->recovery_feature);
  const auto entry=std::find_if(context->feature_plans.begin(),context->feature_plans.end(),
      [&](const auto& f){return f.feature_id==context->recovery_feature;});
  if(measured==context->local_contexts.end() || entry==context->feature_plans.end()) return false;
  auto& feature=context->feature_recovery.at(entry->feature_id);
  feature.interrupted=true;feature.localization_interrupted=true;
  feature.localization_source_plan=measured->second.source_plan_id;
  entry->status=Context::FeaturePlanEntry::Status::Interrupted;
  context->batch_interrupted=true;
  context->interrupted_plan_id=context->plan_id;context->interrupted_feature_id=entry->feature_id;
  context->recovery_home_reached=false;context->recovery_station_reached=false;context->plan_id.clear();
  return true;
}

inline bool applyLocalCutResult(const std::shared_ptr<Context>& context,const Relocalize::Result& result) {
    auto entry=std::find_if(context->feature_plans.begin(),context->feature_plans.end(),
        [&](const auto& f){return f.feature_id==context->recovery_feature;});
    if(entry==context->feature_plans.end()) return false;
    auto& feature=context->feature_recovery.at(entry->feature_id);
    const std::string submitted=context->plan_id;
    const bool recut=feature.recut_plan_id==submitted;
    const auto live=context->snapshot();
    const auto& measured=result.local_context;
    const bool station_identity=!measured.context_id.empty() &&
        measured.source_plan_id==submitted && measured.cut_id==context->cut_id &&
        measured.feature_id==entry->feature_id && recovery::sameVersions(measured.baseline,live) &&
        measured.baseline.scene_id==live.scene_id && measured.baseline.cut_environment_id==live.cut_environment_id;
    const bool measured_identity=(measured.localized || measured.nominal_fallback_approved) && station_identity;
    if(result.success) {
      const auto& c=result.local_context;
      if(result.plan_id.empty() || !measured_identity) {
        context->execution_uncertain=true;context->batch_interrupted=true;
        context->last_error="RelocalizeCut result identity mismatch";return false;
      }
      context->local_contexts[entry->feature_id]=c;
      context->localized_plans.insert(result.plan_id);
      context->local_required_plans.insert(result.plan_id);
      context->plan_id=result.plan_id;
      feature.local_context_id=c.context_id;
      if(recut) feature.recut_plan_id=result.plan_id;
      else {entry->plan_id=result.plan_id;feature.original_plan_id=result.plan_id;}
      if(context->batch_interrupted || context->execution_uncertain) {
        // A successful result can arrive while a halt/cancel is being drained.
        // We are at the station, so retain a recoverable motion lineage instead
        // of allowing an old BT checkpoint to execute the adjusted cut.
        feature.interrupted=true;feature.localization_interrupted=true;
        feature.localization_source_plan=submitted;
        entry->status=Context::FeaturePlanEntry::Status::Interrupted;
        context->batch_interrupted=true;
        context->interrupted_plan_id=result.plan_id;context->interrupted_feature_id=entry->feature_id;
        context->recovery_home_reached=false;context->recovery_station_reached=false;context->plan_id.clear();
        return false;
      }
      context->preparing_candidate=true;
      return true;
    }
    if(result.motion_started) {
      // A failed acquisition still identifies the saved recovery station. It
      // is not a localized estimate and must never authorize an adjusted cut.
      if(station_identity) {
        context->local_contexts[entry->feature_id]=measured;
        feature.local_context_id=measured.context_id;
      }
      // Position is uncertain, cut outcome is not: no torch operation occurred.
      feature.interrupted=true;feature.localization_interrupted=true;
      feature.localization_source_plan=submitted;
      feature.localization_rejected=result.approval_rejected;
      entry->status=Context::FeaturePlanEntry::Status::Interrupted;
      context->batch_interrupted=true;
      context->interrupted_plan_id=submitted;context->interrupted_feature_id=entry->feature_id;
      context->recovery_home_reached=false;context->recovery_station_reached=false;context->plan_id.clear();
    } else {
      // The terminal server result proves that no station motion was submitted.
      context->execution_uncertain=false;context->batch_interrupted=false;
      if(result.approval_rejected && !feature.original_executed) {
        entry->status=Context::FeaturePlanEntry::Status::Rejected;
        entry->message=result.message;context->plan_id.clear();
      }
    }
    return false;
}

inline void installLocalCutNodes(BT::BehaviorTreeFactory& factory,
    const rclcpp::Node::SharedPtr& node,const std::shared_ptr<Context>& context) {
  factory.registerSimpleCondition("CutLocalizationReady",[=](BT::TreeNode&) {
    return (!context->local_required_plans.count(context->plan_id) ||
        context->localized_plans.count(context->plan_id)) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleCondition("LocalInspectionNotRequired",[=](BT::TreeNode&) {
    return context->local_contexts.count(context->recovery_feature) ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
  });
  registerAction<Relocalize>(factory,"RelocalizeCut",node,"relocalize_cut",[=](auto& goal) {
    const auto state=context->snapshot();
    if(!context->independent_batch) return context->rejectGoal("RelocalizeCut","independent_batch");
    if(context->plan_id.empty()) return context->rejectGoal("RelocalizeCut","selected_plan");
    if(context->batch_interrupted) return context->rejectGoal("RelocalizeCut","no_interrupted_batch");
    if(!context->planMatches(state)) return context->rejectGoal("RelocalizeCut","plan_versions_match");
    if(!context->local_required_plans.count(context->plan_id)) return context->rejectGoal("RelocalizeCut","local_required_plan");
    if(!context->admitGoal("RelocalizeCut")) return false;
    goal.cut_id=context->cut_id;goal.plan_id=context->plan_id;
    RCLCPP_INFO(node->get_logger(),
        "[RELOCALIZE REQUEST] feature=%s plan=%s cut=%s; station motion approval is for this feature",
        context->recovery_feature.c_str(),goal.plan_id.c_str(),goal.cut_id.c_str());
    return true;
  },[=](const auto& result) {return applyLocalCutResult(context,result);},context);
}
