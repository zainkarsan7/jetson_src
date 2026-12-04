#pragma once
// Included after Context. Metadata only: never an authorization or motion gate.
inline void rememberInspectionGeometry(const std::shared_ptr<Context>& context,
    const std::string& plan,const std::string& feature,
    const std::vector<recovery::Interval>& intervals) {
  Kerf::Goal geometry;
  {std::lock_guard<std::mutex> lock(context->mutex);geometry.estimate=context->estimate;}
  if(const auto local=context->local_contexts.find(feature);local!=context->local_contexts.end()) {
    geometry.local_context=local->second;geometry.estimate=local->second.estimate;
  }
  geometry.cut_id=context->cut_id;geometry.required_segments={feature};
  geometry.geometry_version=context->requested_plan_state.geometry_version;
  geometry.pose_version=context->requested_plan_state.pose_version;
  geometry.source_plan_id=plan;geometry.attempted_intervals=intervals;
  if(geometry.attempted_intervals.empty()) {
    recovery::Interval entire;entire.segment_id=feature;entire.s0=0;entire.s1=1;
    geometry.attempted_intervals.push_back(entire);
  }
  context->pending_inspection_geometry[plan]=std::move(geometry);
}
inline void commitInspectionGeometry(const std::shared_ptr<Context>& context,const Cut::Result& result) {
  const auto pending=context->pending_inspection_geometry.find(result.plan_id);
  if(pending==context->pending_inspection_geometry.end() || pending->second.cut_id!=result.cut_id) return;
  if(result.executed) {
    auto geometry=pending->second;geometry.source_execution_version=result.execution_version;
    const auto feature=geometry.required_segments.front();
    context->executed_inspection_geometry[feature]=std::move(geometry);
  }
  context->pending_inspection_geometry.erase(pending);
}
inline bool restoreExecutedInspectionContext(const std::shared_ptr<Context>& context,const std::string& feature) {
  const auto found=context->executed_inspection_geometry.find(feature);
  if(found==context->executed_inspection_geometry.end()) return false;
  const auto& local=found->second.local_context;
  if(local.context_id.empty()) context->local_contexts.erase(feature);
  else context->local_contexts[feature]=local;
  context->feature_recovery.at(feature).local_context_id=local.context_id;
  return true;
}
inline void inspectionGeometryForFeature(const std::shared_ptr<Context>& context,Kerf::Goal& goal) {
  const auto executed=context->executed_inspection_geometry.find(context->recovery_feature);
  if(executed!=context->executed_inspection_geometry.end()) {
    goal=executed->second;
    return;
  }
  // Legacy/direct callers retain their current behavior; never label it executed.
  goal=Kerf::Goal{};
  {std::lock_guard<std::mutex> lock(context->mutex);goal.estimate=context->estimate;}
  if(const auto local=context->local_contexts.find(context->recovery_feature);local!=context->local_contexts.end()) {
    goal.local_context=local->second;goal.estimate=local->second.estimate;
  }
}
