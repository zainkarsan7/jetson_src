// Exercise the actual ledger transitions, without starting ROS or motion nodes.
#define HB_ROBOT_BT_STATE_TEST
#include "../src/bt_executor.cpp"
#include <gtest/gtest.h>

TEST(ResidualBatch, PhysicalMergeRetainsLargeSupportedIslandAndAllRepairEvidence) {
  std::vector<recovery::Interval> input;
  for(const auto& pair:std::vector<std::pair<double,double>>{{0,.024691},{.179012,.240741},{.265432,.413580},
      {.419753,.438272},{.462963,.475309},{.481481,.518519},{.530864,.543210},{.567901,.574074},
      {.580247,.592593},{.611111,.617284},{.623457,.629630},{.660494,.666667}}) {
    recovery::Interval i;i.segment_id="web";i.s0=pair.first;i.s1=pair.second;input.push_back(i);
  }
  const auto out=recovery::consolidateRepairs(input,.106522005,.004);
  ASSERT_EQ(out.size(),2u);EXPECT_DOUBLE_EQ(out[0].s0,0);EXPECT_DOUBLE_EQ(out[0].s1,.024691);
  EXPECT_DOUBLE_EQ(out[1].s0,.179012);EXPECT_DOUBLE_EQ(out[1].s1,.666667);
  EXPECT_EQ(input.size(),12u);EXPECT_EQ(recovery::consolidateRepairs(input,.106522005,0).size(),12u);
  EXPECT_EQ(recovery::consolidateRepairs(input,0,.004).size(),12u);
}

TEST(ResidualBatch, InterruptedOrRejectedIntervalDoesNotClearSiblings) {
  recovery::FeatureRecoveryState f;f.residual_batch_active=true;
  recovery::Interval a,b;a.segment_id=b.segment_id="web";a.s0=.1;a.s1=.2;b.s0=.7;b.s1=.8;
  f.residual_batch_pending={a,b};f.planned_interval=a;
  ASSERT_TRUE(f.consumeResidual(true));ASSERT_EQ(f.residual_batch_pending.size(),1u);
  EXPECT_DOUBLE_EQ(f.residual_batch_pending.front().s0,.7);EXPECT_EQ(f.residual_batch_unresolved.size(),1u);
  EXPECT_FALSE(f.consumeResidual(true));EXPECT_EQ(f.residual_batch_pending.size(),1u);
}

TEST(InspectionProjection, FreezeExecutedGeometryAndIgnoreLaterUnexecutedLocalization) {
  auto c=std::make_shared<Context>();c->cut_id="cut";c->recovery_feature="web";
  c->estimate.profile_name="IPN_160";c->estimate.pose.orientation.w=1;
  auto& local=c->local_contexts["web"];local.context_id="first";local.estimate=c->estimate;
  local.estimate.pose.position.y=.012;local.feature_id="web";
  rememberInspectionGeometry(c,"first_plan","web",{});
  // The dispatch snapshot is immutable even if a new context arrives before result handling.
  local.context_id="second";local.estimate.pose.position.y=.030;
  Cut::Result r;r.cut_id="cut";r.plan_id="first_plan";r.executed=true;r.execution_version=42;
  commitInspectionGeometry(c,r);
  Kerf::Goal g;inspectionGeometryForFeature(c,g);
  EXPECT_EQ(g.source_plan_id,"first_plan");EXPECT_EQ(g.source_execution_version,42u);
  EXPECT_EQ(g.local_context.context_id,"first");EXPECT_DOUBLE_EQ(g.estimate.pose.position.y,.012);
  ASSERT_EQ(g.attempted_intervals.size(),1u);EXPECT_DOUBLE_EQ(g.attempted_intervals[0].s1,1);
  rememberInspectionGeometry(c,"second_plan","web",{});
  r.plan_id="second_plan";r.executed=false;commitInspectionGeometry(c,r);
  inspectionGeometryForFeature(c,g);EXPECT_EQ(g.source_plan_id,"first_plan");
  c->feature_recovery["web"].local_context_id="second";
  ASSERT_TRUE(restoreExecutedInspectionContext(c,"web"));
  EXPECT_EQ(c->local_contexts.at("web").context_id,"first");
  EXPECT_EQ(c->feature_recovery.at("web").local_context_id,"first");
}

TEST(InspectionProjection, RecutCarriesGlobalFeatureIntervalWithoutRenormalizing) {
  auto c=std::make_shared<Context>();c->cut_id="cut";c->recovery_feature="web";
  recovery::Interval interval;interval.segment_id="web";interval.s0=.2;interval.s1=.4;
  rememberInspectionGeometry(c,"recut","web",{interval});
  Cut::Result r;r.plan_id="recut";r.cut_id="different";r.executed=true;r.execution_version=43;
  commitInspectionGeometry(c,r);EXPECT_TRUE(c->executed_inspection_geometry.empty());
  r.cut_id="cut";r.interrupted=true;commitInspectionGeometry(c,r);
  Kerf::Goal g;inspectionGeometryForFeature(c,g);
  EXPECT_EQ(g.source_plan_id,"recut");ASSERT_EQ(g.attempted_intervals.size(),1u);
  EXPECT_DOUBLE_EQ(g.attempted_intervals[0].s0,.2);EXPECT_DOUBLE_EQ(g.attempted_intervals[0].s1,.4);
  EXPECT_EQ(g.required_segments,std::vector<std::string>{"web"});
  EXPECT_TRUE(c->pending_inspection_geometry.empty());
}

TEST(RecutPermission, RepeatedAndPartiallyOverlappingResidualsRemainEligible) {
  recovery::Interval previous;previous.segment_id="web";previous.s0=.2;previous.s1=.4;
  const std::vector<recovery::Interval> history(5,previous);
  auto selected=selectRecutInterval({previous},history);
  ASSERT_TRUE(selected);EXPECT_DOUBLE_EQ(selected->s0,.2);EXPECT_DOUBLE_EQ(selected->s1,.4);
  auto shifted=previous;shifted.s0=.3;shifted.s1=.5;
  selected=selectRecutInterval({shifted},history);
  ASSERT_TRUE(selected);EXPECT_DOUBLE_EQ(selected->s0,.3);EXPECT_DOUBLE_EQ(selected->s1,.5);
  EXPECT_EQ(history.size(),5u); // Selection never clears physical history.
}

TEST(RecutPermission, PreferUnattemptedMaterialWithoutBridgingObservedGaps) {
  recovery::Interval old;old.segment_id="web";old.s0=0;old.s1=.2;
  auto fresh=old;fresh.s0=.6;fresh.s1=.8;
  auto selected=selectRecutInterval({old,fresh},{old});
  ASSERT_TRUE(selected);EXPECT_DOUBLE_EQ(selected->s0,.6);EXPECT_DOUBLE_EQ(selected->s1,.8);
  EXPECT_FALSE(selectRecutInterval({}, {old}));
}

static std::shared_ptr<Context> liveAdmission() {
  auto c=std::make_shared<Context>();c->received=c->supervision_received=c->task_callback_received=Clock::now();
  c->state.scene_valid=c->state.workpiece_pose_valid=c->state.supervision_valid=c->state.imu_stable=true;
  c->supervision_received_any=true;c->supervision.supervision_valid=c->supervision.imu_stable=true;
  c->supervision.state=Supervision::STABLE;return c;
}
TEST(GoalAdmission, TaskGraceDoesNotRelaxPlatformSupervision) {
  auto c=liveAdmission();c->received=Clock::now()-1000ms;
  EXPECT_TRUE(c->admitGoal("InspectKerf"));
  c->supervision_received=Clock::now()-1000ms;
  EXPECT_FALSE(c->admitGoal("InspectKerf"));EXPECT_TRUE(c->goal_retryable);
  EXPECT_NE(c->last_error.find("platform_fresh"),std::string::npos);
}
TEST(GoalAdmission, StaleTaskCanWaitButKnownPoseInvalidationCannot) {
  auto c=liveAdmission();c->received=Clock::now()-1600ms;
  EXPECT_FALSE(c->admitGoal("RelocalizeCut"));EXPECT_TRUE(c->goal_retryable);
  EXPECT_NE(c->last_error.find("task_fresh"),std::string::npos);
  c->state.workpiece_pose_valid=false;
  EXPECT_FALSE(c->admitGoal("RelocalizeCut"));EXPECT_FALSE(c->goal_retryable);
  EXPECT_NE(c->last_error.find("pose_valid"),std::string::npos);
}
TEST(GoalAdmission, StationaryInspectionWaitsBeyondFiveSecondsWithoutDispatching) {
  auto c=liveAdmission();c->received=Clock::now()-2s;
  EXPECT_FALSE(c->admitGoal("InspectKerf"));
  EXPECT_TRUE(c->continueAdmissionWait("InspectKerf",60s));
  EXPECT_TRUE(c->continueAdmissionWait("RelocalizeCut",60s));
  EXPECT_FALSE(c->continueAdmissionWait("ExecuteCut",60s));
  c->state.motion_fault_active=true;
  EXPECT_FALSE(c->admitGoal("InspectKerf"));
  EXPECT_FALSE(c->continueAdmissionWait("InspectKerf",60s));
  c->state.motion_fault_active=false;c->received=Clock::now();
  EXPECT_TRUE(c->admitGoal("InspectKerf"));
}
TEST(GoalAdmission, DeferralRetainsLedgerWithoutBlockingUncutFeatures) {
  auto c=liveAdmission();c->independent_batch=true;c->recovery_feature="top";c->execution_uncertain=true;
  c->feature_plans.push_back({"top","old",Context::FeaturePlanEntry::Status::RecoveredPendingInspection,""});
  c->feature_recovery["top"].original_executed=true;c->feature_recovery["top"].last_motion_epoch=42;
  EXPECT_FALSE(deferInspectionFeature(c));
  c->recovery_home_reached=true;
  EXPECT_TRUE(deferInspectionFeature(c));EXPECT_FALSE(c->execution_uncertain);
  EXPECT_EQ(c->feature_recovery["top"].last_motion_epoch,42u);
  EXPECT_EQ(c->feature_plans.front().status,Context::FeaturePlanEntry::Status::Deferred);
}

static std::shared_ptr<Context> interruptedLocalFeature(bool cut_executed=false) {
  auto c=std::make_shared<Context>();
  c->independent_batch=true;c->batch_interrupted=true;
  c->recovery_admitted=true;c->recovery_home_reached=true;
  c->interrupted_plan_id="adjusted";c->interrupted_feature_id="web";
  c->feature_plans.push_back({"web","adjusted",Context::FeaturePlanEntry::Status::Interrupted,""});
  auto& f=c->feature_recovery["web"];
  f.original_plan_id="adjusted";f.interrupted=true;f.localization_interrupted=true;
  f.localization_source_plan="nominal";f.local_context_id="measured";
  f.original_executed=cut_executed;f.last_motion_epoch=cut_executed?42:0;
  c->local_contexts["web"].context_id="measured";
  c->local_contexts["web"].source_plan_id="nominal";
  return c;
}

TEST(LocalCutRecovery, UncutFeatureReturnsToNominalWithoutInventingExecution) {
  auto c=interruptedLocalFeature();ASSERT_TRUE(markFeatureRecovered(c));
  EXPECT_EQ(c->feature_plans.front().status,Context::FeaturePlanEntry::Status::Ready);
  EXPECT_EQ(c->feature_plans.front().plan_id,"nominal");
  const auto& f=c->feature_recovery.at("web");
  EXPECT_FALSE(f.original_executed);EXPECT_EQ(f.last_motion_epoch,0u);
  EXPECT_TRUE(c->local_contexts.empty());EXPECT_TRUE(c->precut_recovered);
  EXPECT_FALSE(c->batch_interrupted);EXPECT_FALSE(featureReadyForInspection(c));
}

TEST(LocalCutRecovery, RejectedAdjustedCutStaysRejectedAfterReturningHome) {
  auto c=interruptedLocalFeature();c->feature_recovery["web"].localization_rejected=true;
  ASSERT_TRUE(markFeatureRecovered(c));
  EXPECT_EQ(c->feature_plans.front().status,Context::FeaturePlanEntry::Status::Rejected);
  EXPECT_FALSE(c->feature_recovery["web"].original_executed);
}

TEST(LocalCutRecovery, PreviouslyCutFeatureStillRequiresInspectionAndRetainsCorrection) {
  auto c=interruptedLocalFeature(true);ASSERT_TRUE(markFeatureRecovered(c));
  EXPECT_EQ(c->feature_plans.front().status,Context::FeaturePlanEntry::Status::RecoveredPendingInspection);
  EXPECT_EQ(c->feature_recovery["web"].last_motion_epoch,42u);
  EXPECT_EQ(c->local_contexts.at("web").context_id,"measured");
  EXPECT_TRUE(featureReadyForInspection(c));EXPECT_FALSE(c->precut_recovered);
}

TEST(LocalCutRecovery, ConfirmedRecoveryKeepsPendingResidualsAndTheirParent) {
  auto c=interruptedLocalFeature(true);
  auto& f=c->feature_recovery.at("web");
  f.residual_batch_active=true;
  recovery::Interval failed;failed.segment_id="web";failed.s0=.2;failed.s1=.3;
  auto next=failed;next.s0=.5;next.s1=.6;
  f.planned_interval=failed;f.residual_batch_pending={failed,next};
  ASSERT_TRUE(markFeatureRecovered(c));
  EXPECT_TRUE(f.residual_batch_active);
  ASSERT_EQ(f.residual_batch_pending.size(),1u);
  EXPECT_DOUBLE_EQ(f.residual_batch_pending.front().s0,.5);
  ASSERT_EQ(f.residual_batch_unresolved.size(),1u);
  EXPECT_DOUBLE_EQ(f.residual_batch_unresolved.front().s0,.2);
  EXPECT_EQ(f.original_plan_id,"adjusted");
  EXPECT_EQ(c->local_contexts.at("web").context_id,"measured");
  EXPECT_FALSE(c->execution_uncertain);
}

TEST(LocalCutRecovery, StationCompletionPreservesCorrectionAndRequiresInspection) {
  auto c=interruptedLocalFeature(true);c->cut_id="cut";c->recovery_home_reached=false;
  auto& local=c->local_contexts.at("web");local.localized=true;local.feature_id="web";local.cut_id="cut";
  RecoverCut::Result result;result.success=true;result.station_reached=true;result.local_context_id="measured";
  ASSERT_TRUE(applyRecoveryResult(c,result));
  EXPECT_FALSE(c->recovery_home_reached);EXPECT_TRUE(c->recovery_station_reached);
  ASSERT_TRUE(markFeatureRecovered(c));
  EXPECT_TRUE(featureReadyForInspection(c));EXPECT_FALSE(c->precut_recovered);
  EXPECT_EQ(c->feature_recovery.at("web").last_motion_epoch,42u);
  EXPECT_EQ(c->local_contexts.at("web").context_id,"measured");
  EXPECT_FALSE(c->recovery_station_reached);
}

TEST(LocalCutRecovery, WrongStationContextOrAmbiguousDestinationCannotClearInterruption) {
  auto c=interruptedLocalFeature(true);c->cut_id="cut";
  auto& local=c->local_contexts.at("web");local.localized=true;local.feature_id="web";local.cut_id="cut";
  RecoverCut::Result result;result.success=true;result.station_reached=true;result.local_context_id="wrong";
  EXPECT_FALSE(applyRecoveryResult(c,result));EXPECT_FALSE(markFeatureRecovered(c));
  result.local_context_id="measured";result.home_reached=true;
  EXPECT_FALSE(applyRecoveryResult(c,result));
  result.home_reached=false;result.interrupted=true;
  EXPECT_FALSE(applyRecoveryResult(c,result));
  result.interrupted=false;result.pose_revalidation_required=true;
  EXPECT_FALSE(applyRecoveryResult(c,result));EXPECT_TRUE(c->batch_interrupted);
}

TEST(LocalCutRecovery, PrecutStationCompletionRestoresOriginalWithoutInventingCutOrHome) {
  auto c=interruptedLocalFeature(false);c->cut_id="cut";c->recovery_home_reached=false;
  auto& local=c->local_contexts.at("web");local.localized=false;local.feature_id="web";local.cut_id="cut";
  RecoverCut::Result result;result.success=true;result.station_reached=true;result.local_context_id="measured";
  ASSERT_TRUE(applyRecoveryResult(c,result));EXPECT_FALSE(c->recovery_home_reached);
  ASSERT_TRUE(markFeatureRecovered(c));EXPECT_FALSE(c->batch_interrupted);
  EXPECT_EQ(c->feature_plans.front().status,Context::FeaturePlanEntry::Status::Ready);
  EXPECT_EQ(c->feature_plans.front().plan_id,"nominal");EXPECT_TRUE(c->local_contexts.empty());
  EXPECT_TRUE(c->precut_recovered);EXPECT_FALSE(featureReadyForInspection(c));
  EXPECT_FALSE(c->feature_recovery.at("web").original_executed);
  EXPECT_EQ(c->feature_recovery.at("web").last_motion_epoch,0u);
}

TEST(LocalCutRecovery, FailedFitRetainsUnlocalizedStationIdentityForRecovery) {
  auto c=interruptedLocalFeature();c->cut_id="cut";c->plan_id="nominal";c->recovery_feature="web";
  c->local_contexts.clear();c->batch_interrupted=false;
  Relocalize::Result result;result.motion_started=true;result.success=false;
  auto& station=result.local_context;station.context_id="nominal/station";station.source_plan_id="nominal";
  station.cut_id="cut";station.feature_id="web";station.baseline=c->state;station.localized=false;
  EXPECT_FALSE(applyLocalCutResult(c,result));ASSERT_TRUE(knownInterruptedFeature(c));
  ASSERT_EQ(c->local_contexts.at("web").context_id,"nominal/station");
  EXPECT_FALSE(c->local_contexts.at("web").localized);
  RecoverCut::Result recovered;recovered.success=true;recovered.station_reached=true;recovered.local_context_id=station.context_id;
  EXPECT_TRUE(applyRecoveryResult(c,recovered));EXPECT_TRUE(markFeatureRecovered(c));
  EXPECT_FALSE(featureReadyForInspection(c));EXPECT_TRUE(c->precut_recovered);
}

TEST(LocalCutRecovery, PrecutStationMustMatchSourcePlanAndContext) {
  auto c=interruptedLocalFeature();c->cut_id="cut";
  auto& local=c->local_contexts.at("web");local.feature_id="web";local.cut_id="cut";local.localized=false;
  RecoverCut::Result result;result.success=true;result.station_reached=true;result.local_context_id="measured";
  local.source_plan_id="unrelated";EXPECT_FALSE(applyRecoveryResult(c,result));
  local.source_plan_id="nominal";result.local_context_id="unrelated";EXPECT_FALSE(applyRecoveryResult(c,result));
  result.local_context_id="measured";c->recovery_admitted=false;EXPECT_FALSE(applyRecoveryResult(c,result));
}

TEST(LocalCutRecovery, PrecutHomeResultRequiresAdmissionAndRestoresTheOriginalPlan) {
  auto c=interruptedLocalFeature(false);c->recovery_admitted=false;
  RecoverCut::Result result;result.success=true;result.home_reached=true;
  EXPECT_FALSE(applyRecoveryResult(c,result));EXPECT_FALSE(c->recovery_home_reached);
  c->recovery_admitted=true;
  ASSERT_TRUE(applyRecoveryResult(c,result));ASSERT_TRUE(markFeatureRecovered(c));
  EXPECT_TRUE(c->precut_recovered);EXPECT_TRUE(c->local_contexts.empty());
  EXPECT_EQ(c->feature_plans.front().plan_id,"nominal");
}

TEST(LocalCutRecovery, UnconfirmedHomeCannotResetUncutFeature) {
  auto c=interruptedLocalFeature();c->recovery_home_reached=false;
  EXPECT_FALSE(markFeatureRecovered(c));EXPECT_TRUE(c->batch_interrupted);
  EXPECT_EQ(c->feature_plans.front().status,Context::FeaturePlanEntry::Status::Interrupted);
}

TEST(FeatureDeferral, ContainmentIsRequiredButSuccessfulRecoveryIsNot) {
  auto c=interruptedLocalFeature();c->recovery_home_reached=false;
  for(const auto* outcome:{"RECOVERY_REQUIRED","NEEDS_INSPECTION","PAUSED"}) {
    EXPECT_TRUE(canDeferSelectedFeature(c,outcome,true,false,false));
    EXPECT_FALSE(canDeferSelectedFeature(c,outcome,false,false,false));
    EXPECT_FALSE(canDeferSelectedFeature(c,outcome,true,true,false));
    EXPECT_FALSE(canDeferSelectedFeature(c,outcome,true,false,true));
  }
  EXPECT_FALSE(canDeferSelectedFeature(c,"RECOVERING",false,false,false));
  EXPECT_FALSE(canDeferSelectedFeature(c,"CANCELED_SAFE",true,false,false));
  c->cancellation_waiters.push_back([]{return false;});
  EXPECT_FALSE(canDeferSelectedFeature(c,"RECOVERY_REQUIRED",true,false,false));
  EXPECT_FALSE(deferInspectionFeature(c));
}

TEST(FeatureDeferral, TwoFlangeDeferralsSelectWebAndKeepInterruptedHistory) {
  using Status=Context::FeaturePlanEntry::Status;
  auto c=liveAdmission();c->independent_batch=true;c->cut_id="cut";
  c->required_segments={"top_flange","bottom_flange","left_web"};
  for(const auto& name:c->required_segments) {
    c->feature_plans.push_back({name,name+"_plan",Status::Ready,""});
    c->feature_recovery[name].original_plan_id=name+"_plan";
  }
  c->recovery_feature="top_flange";c->feature_plans[0].status=Status::RecoveredPendingInspection;
  c->feature_recovery["top_flange"].original_executed=true;
  c->feature_recovery["top_flange"].last_motion_epoch=42;
  EXPECT_FALSE(deferInspectionFeature(c));c->recovery_home_reached=true;
  ASSERT_TRUE(deferInspectionFeature(c));ASSERT_TRUE(selectRecoveryFeature(c));
  EXPECT_EQ(c->recovery_feature,"bottom_flange");EXPECT_EQ(c->plan_id,"bottom_flange_plan");
  // Reproduce an interrupted pre-cut station transit, with failed/unavailable recovery.
  c->batch_interrupted=true;c->execution_uncertain=true;c->plan_id.clear();
  c->interrupted_feature_id="bottom_flange";c->interrupted_plan_id="bottom_flange_plan";
  c->feature_plans[1].status=Status::Interrupted;
  auto& bottom=c->feature_recovery["bottom_flange"];
  bottom.interrupted=true;bottom.localization_interrupted=true;bottom.localization_source_plan="bottom_flange_plan";
  ASSERT_TRUE(knownInterruptedFeature(c));EXPECT_FALSE(deferInspectionFeature(c));
  c->recovery_home_reached=true;ASSERT_TRUE(deferInspectionFeature(c));
  EXPECT_TRUE(bottom.interrupted);EXPECT_TRUE(bottom.localization_interrupted);
  EXPECT_FALSE(bottom.original_executed);EXPECT_EQ(bottom.last_motion_epoch,0u);
  EXPECT_FALSE(c->batch_interrupted);EXPECT_FALSE(c->execution_uncertain);
  EXPECT_TRUE(c->interrupted_feature_id.empty());EXPECT_TRUE(c->plan_id.empty());
  ASSERT_TRUE(selectRecoveryFeature(c));
  EXPECT_EQ(c->recovery_feature,"left_web");EXPECT_EQ(c->plan_id,"left_web_plan");
  EXPECT_EQ(c->feature_plans[0].status,Status::Deferred);
  EXPECT_EQ(c->feature_plans[1].status,Status::Deferred);
  EXPECT_EQ(c->feature_recovery["top_flange"].last_motion_epoch,42u);
  EXPECT_FALSE(allFeaturesAccepted(c));
}

TEST(FeatureDeferral, InterruptedTargetWinsOverStaleSelectionAndCannotDeferTwice) {
  auto c=interruptedLocalFeature(true);c->recovery_feature="stale_selection";
  ASSERT_TRUE(deferInspectionFeature(c));
  EXPECT_EQ(c->feature_plans.front().status,Context::FeaturePlanEntry::Status::Deferred);
  EXPECT_EQ(c->feature_recovery.at("web").last_motion_epoch,42u);
  EXPECT_TRUE(c->feature_recovery.at("web").interrupted);
  EXPECT_FALSE(deferInspectionFeature(c));
  EXPECT_FALSE(allFeaturesVerified(c));
}

TEST(FeatureDeferral, PendingReturnKeepsSelectedFeatureUntilConfirmedHome) {
  auto c=interruptedLocalFeature(true);
  c->recovery_home_reached=false;c->defer_home_pending=true;
  c->defer_feature_id="web";c->defer_plan_id="adjusted";
  EXPECT_FALSE(deferInspectionFeature(c));EXPECT_EQ(c->activePlanId(),"adjusted");
  EXPECT_TRUE(c->batch_interrupted);EXPECT_TRUE(c->defer_home_pending);
  c->recovery_home_reached=true;c->defer_feature_id="other";
  EXPECT_FALSE(deferInspectionFeature(c));
  c->defer_feature_id="web";ASSERT_TRUE(deferInspectionFeature(c));
  EXPECT_FALSE(c->defer_home_pending);EXPECT_TRUE(c->defer_plan_id.empty());
  EXPECT_EQ(c->feature_recovery.at("web").last_motion_epoch,42u);
}

TEST(FeatureDeferral, ActivePlanLogRetainsExecutedAndInterruptedPlanIdentity) {
  auto c=interruptedLocalFeature(true);c->recovery_feature="web";
  EXPECT_EQ(c->activePlanId(),"adjusted");
  c->batch_interrupted=false;c->executed_inspection_geometry["web"].source_plan_id="executed_recut";
  EXPECT_EQ(c->activePlanId(),"executed_recut");
  c->plan_id="next_pending";EXPECT_EQ(c->activePlanId(),"next_pending");
  c->plan_id.clear();c->executed_inspection_geometry.clear();EXPECT_EQ(c->activePlanId(),"adjusted");
}

TEST(LocalCutRecovery, LateSuccessDuringCancellationStillHasReturnHomeLineage) {
  auto c=interruptedLocalFeature();
  c->plan_id="nominal";c->recovery_feature="web";c->cut_id="cut";
  c->execution_uncertain=true; // Generic adapter is draining a canceled action.
  Relocalize::Result result;result.success=true;result.motion_started=true;result.plan_id="adjusted";
  auto& measured=result.local_context;
  measured.context_id="new";measured.localized=true;measured.cut_id="cut";
  measured.feature_id="web";measured.source_plan_id="nominal";measured.baseline=c->state;
  EXPECT_FALSE(applyLocalCutResult(c,result));
  EXPECT_TRUE(knownInterruptedFeature(c));EXPECT_EQ(c->interrupted_plan_id,"adjusted");
  EXPECT_EQ(c->feature_recovery["web"].last_motion_epoch,0u);
  EXPECT_EQ(c->feature_recovery["web"].localization_source_plan,"nominal");
}

TEST(LocalCutRecovery, TerminalNoMotionClearsOnlyTheAdapterUncertainty) {
  auto c=interruptedLocalFeature();c->plan_id="nominal";c->recovery_feature="web";
  c->execution_uncertain=true;c->feature_recovery["web"].interrupted=false;
  c->feature_plans.front().status=Context::FeaturePlanEntry::Status::Selected;
  Relocalize::Result result;result.motion_started=false;
  EXPECT_FALSE(applyLocalCutResult(c,result));
  EXPECT_FALSE(c->execution_uncertain);EXPECT_FALSE(c->batch_interrupted);
  EXPECT_FALSE(c->feature_recovery["web"].original_executed);
}

TEST(LocalCutRecovery, FailureBetweenStationAndExecuteRetainsRecoveryLineage) {
  auto c=interruptedLocalFeature();c->batch_interrupted=false;
  c->plan_id="adjusted";c->localized_plans.insert("adjusted");c->recovery_feature="web";
  c->local_contexts["web"].source_plan_id="nominal";
  c->feature_recovery["web"].interrupted=false;
  ASSERT_TRUE(markPendingLocalMotionInterrupted(c));
  EXPECT_TRUE(knownInterruptedFeature(c));EXPECT_EQ(c->interrupted_plan_id,"adjusted");
  EXPECT_EQ(c->feature_recovery["web"].last_motion_epoch,0u);
  EXPECT_FALSE(markPendingLocalMotionInterrupted(c));
}

TEST(LocalCutRecovery, DifferentLocalContextCannotVerifyEvenWithMatchingGlobalVersions) {
  recovery::State s;s.supervision_valid=true;s.imu_stable=true;s.scene_valid=true;s.workpiece_pose_valid=true;
  recovery::FeatureRecoveryState f;f.local_context_id="new";
  auto& e=f.evidence;e.cut_id="cut";e.required_segments={"web"};e.registration_valid=true;
  e.observed_fraction=1;e.open_fraction=1;e.unknown_fraction=0;
  hb_robot_interfaces::msg::KerfSegmentEvidence bin;
  bin.interval.segment_id="web";bin.interval.s0=0;bin.interval.s1=1;
  bin.observed_fraction=1;bin.open_fraction=1;bin.confidence=1;bin.through_thickness_observed=true;
  e.segments={bin};e.local_context_id="old";
  EXPECT_FALSE(f.verified(s,"cut","web"));
  e.local_context_id="new";EXPECT_TRUE(f.verified(s,"cut","web"));
}

TEST(LocalCutTree, OptionalMeasurementPrecedesOriginalAndRecutAndFailurePreventsCut) {
  for(const bool enabled:{false,true}) for(const bool successful:{false,true}) {
    BT::BehaviorTreeFactory factory;
    std::vector<std::string> calls;bool executed=false,verified=false,localized=!enabled;
    factory.registerSimpleCondition("ResidualBatchActive",[](BT::TreeNode&) {return BT::NodeStatus::FAILURE;});
    for(const std::string name:{"InspectProfile","AwaitPlanningReference","WorkpiecePoseValid",
        "CaptureCutEnvironment","PlanCut","SelectRecoveryFeature","AwaitExecutionReady",
        "CutLocalizationReady","RelocalizeCut","ExecuteCut","FeatureReadyForInspection",
        "InspectKerf","ValidateKerf","KerfAccepted","ResidualDetected","BeginResidualBatch","PlanRecut",
        "ExecuteRecut","AllActiveFeaturesAccepted"}) {
      factory.registerSimpleAction(name,[&,name](BT::TreeNode&) {
        calls.push_back(name);bool ok=true;
        if(name=="CutLocalizationReady") ok=localized;
        if(name=="RelocalizeCut") {ok=successful;localized=successful;}
        if(name=="ExecuteCut") {EXPECT_TRUE(localized);executed=true;}
        if(name=="FeatureReadyForInspection") ok=executed;
        if(name=="KerfAccepted") ok=verified;
        if(name=="PlanRecut") localized=!enabled;
        if(name=="ExecuteRecut") {EXPECT_TRUE(localized);verified=true;}
        return ok?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
      });
    }
    factory.registerBuilder<hb_robot_task_planner::ForEachPending>("ForEachRecoveryFeature",
        [&](const auto& name,const auto& config) {
          return std::make_unique<hb_robot_task_planner::ForEachPending>(name,config,[&]{return !verified;});
        });
    factory.registerBuilder<hb_robot_task_planner::ForEachPending>("ForEachResidual",
        [&](const auto& name,const auto& config) {
          return std::make_unique<hb_robot_task_planner::ForEachPending>(name,config,[&]{return !verified;});
        });
    factory.registerBuilder<hb_robot_task_planner::ForEachPending>("ForEachResidualBatch",
        [&](const auto& name,const auto& config) {
          return std::make_unique<hb_robot_task_planner::ForEachPending>(name,config,[&]{return !verified;});
        });
    auto tree=factory.createTreeFromFile(INDEPENDENT_TREE);
    auto status=BT::NodeStatus::RUNNING;
    for(int ticks=0;ticks<20 && status==BT::NodeStatus::RUNNING;++ticks) status=tree.tickRoot();
    EXPECT_EQ(status,enabled && !successful?BT::NodeStatus::FAILURE:BT::NodeStatus::SUCCESS);
    EXPECT_EQ(std::count(calls.begin(),calls.end(),"RelocalizeCut"),enabled?(successful?2:1):0);
    if(enabled && !successful) { EXPECT_FALSE(executed); }
  }
}

TEST(ProfileInspectionPolicy, SuccessfulBudgetLimitedFitIsAccepted) {
  Inspect::Result r;r.success=true;r.rms_error=0.012;r.inlier_fraction=0.25;r.coverage=0.15;
  EXPECT_TRUE(usableProfileInspectionResult(r));
  r.success=false;EXPECT_FALSE(usableProfileInspectionResult(r));
  r.success=true;r.rms_error=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(usableProfileInspectionResult(r));
}
TEST(ProfileInspectionPolicy, GoalParametersRejectInvalidCountsAndRanges) {
  EXPECT_TRUE(validProfileInspectionSettings(5,4,0.75,0.4));
  EXPECT_FALSE(validProfileInspectionSettings(0,3,0.75,0.4));
  EXPECT_FALSE(validProfileInspectionSettings(3,-1,0.75,0.4));
  EXPECT_FALSE(validProfileInspectionSettings(int64_t{1}<<32,3,0.75,0.4));
  EXPECT_FALSE(validProfileInspectionSettings(3,3,0.0,0.4));
  EXPECT_FALSE(validProfileInspectionSettings(3,3,0.75,std::numeric_limits<double>::infinity()));
}

TEST(KerfOperationalVerdict, AcceptedDoesNotClaimSeparationAndNegativeBinRequestsRecut) {
  auto c=liveAdmission();c->cut_id="cut";c->state.execution_version=9;
  recovery::Evidence e;e.use_kerf_support=true;e.registration_valid=true;e.cut_id="cut";
  e.execution_version=9;e.required_segments={"web"};
  hb_robot_interfaces::msg::KerfIdentification id;id.cut_id="cut";id.feature_id="web";
  id.source_plan_id="actual";id.source_execution_version=8;id.inspection_id=42;id.frames=1;
  id.acceptance_threshold=.8;id.laser_complete=true;
  hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=0;b.s1=1;b.process_coverage=b.gap_coverage=1;
  b.process_support=b.gap_support=b.combined_support=1;b.verdict=b.KERF;id.bins={b};e.identifications={id};
  auto v=recovery::evaluateFeature(e,c->state,"cut","web",8);
  EXPECT_EQ(v.status,recovery::State::KERF_ACCEPTED);EXPECT_TRUE(recovery::accepted(v.status));
  recovery::FeatureRecoveryState ledger;ledger.evidence=e;ledger.last_motion_epoch=8;
  EXPECT_TRUE(ledger.accepted(c->state,"cut","web"));EXPECT_FALSE(ledger.verified(c->state,"cut","web"));
  e.identifications[0].bins[0].process_support=0;e.identifications[0].bins[0].verdict=b.NO_SUPPORT;
  v=recovery::evaluateFeature(e,c->state,"cut","web",8);EXPECT_EQ(v.status,recovery::State::RECUT_REQUIRED);
  ASSERT_EQ(v.residuals.size(),1u);EXPECT_EQ(v.residuals[0].segment_id,"web");
  e.identifications[0].bins[0].process_support=std::numeric_limits<double>::quiet_NaN();
  e.identifications[0].bins[0].process_coverage=0;e.identifications[0].bins[0].verdict=b.UNKNOWN;
  v=recovery::evaluate(e,c->state,"cut");
  EXPECT_EQ(v.status,recovery::State::RECUT_REQUIRED);
  const auto intervals=recovery::repairIntervals(v.residuals);ASSERT_EQ(intervals.size(),1u);
  EXPECT_DOUBLE_EQ(intervals[0].s0,0.);EXPECT_DOUBLE_EQ(intervals[0].s1,1.);
  e.execution_version=8;
  EXPECT_EQ(recovery::evaluate(e,c->state,"cut").status,recovery::State::INVALID_OBSERVATION);
  e.execution_version=9;
  e.identifications[0].pose_version=999;
  EXPECT_EQ(recovery::evaluate(e,c->state,"cut").status,recovery::State::INVALID_OBSERVATION);
}

TEST(KerfOperationalVerdict, NegativeBinsSurviveUnknownNeighborsAndStaySeparateAcrossGreen) {
  auto c=liveAdmission();c->state.execution_version=9;
  recovery::Evidence e;e.use_kerf_support=true;e.registration_valid=true;e.cut_id="cut";
  e.execution_version=9;e.required_segments={"web"};
  hb_robot_interfaces::msg::KerfIdentification id;id.cut_id="cut";id.feature_id="web";
  id.source_plan_id="actual";id.source_execution_version=8;id.inspection_id=42;id.frames=1;
  id.acceptance_threshold=.8;id.laser_complete=true;
  for(int i=0;i<5;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=i/5.;b.s1=(i+1)/5.;
    b.gap_coverage=b.gap_support=1;
    b.process_coverage=i==0?0:1;b.process_support=i==0?NAN:i==3?1:0;
    b.verdict=i==0?b.UNKNOWN:i==3?b.KERF:b.NO_SUPPORT;id.bins.push_back(b);
  }
  e.identifications={id};const auto v=recovery::evaluateFeature(e,c->state,"cut","web",8);
  ASSERT_EQ(v.status,recovery::State::RECUT_REQUIRED);ASSERT_EQ(v.residuals.size(),4u);
  auto intervals=recovery::repairIntervals(v.residuals);ASSERT_EQ(intervals.size(),2u);
  EXPECT_DOUBLE_EQ(intervals[0].s0,0.);EXPECT_DOUBLE_EQ(intervals[0].s1,.6);
  EXPECT_DOUBLE_EQ(intervals[1].s0,.8);EXPECT_DOUBLE_EQ(intervals[1].s1,1.);
}

TEST(KerfOperationalVerdict, GapWeightedPolicyAcceptsGapDespiteBadOrUnknownVoltage) {
  recovery::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"web"};
  hb_robot_interfaces::msg::KerfIdentification id;id.cut_id="cut";id.feature_id="web";
  id.source_plan_id="actual";id.source_execution_version=8;id.inspection_id=42;id.frames=3;
  id.acceptance_threshold=.8;id.laser_complete=true;id.support_policy="gap_weighted";id.gap_weight=.8;
  hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=0;b.s1=1;b.gap_coverage=b.gap_support=1;
  b.process_coverage=1;b.process_support=0;b.combined_support=.8;b.verdict=b.KERF;
  id.bins={b};e.identifications={id};
  auto verdict=recovery::evaluateOperationalSupport(e);
  EXPECT_EQ(verdict.status,recovery::State::KERF_ACCEPTED);EXPECT_TRUE(verdict.residuals.empty());
  e.identifications[0].bins[0].process_coverage=0;
  e.identifications[0].bins[0].process_support=NAN;
  EXPECT_EQ(recovery::evaluateOperationalSupport(e).status,recovery::State::KERF_ACCEPTED);
  e.identifications[0].laser_complete=false;
  EXPECT_EQ(recovery::evaluateOperationalSupport(e).status,recovery::State::RECUT_REQUIRED);
  e.identifications[0].laser_complete=true;e.identifications[0].support_policy="minimum";
  EXPECT_EQ(recovery::evaluateOperationalSupport(e).status,recovery::State::RECUT_REQUIRED);
  e.identifications[0].support_policy=""; // Legacy serialized/default evidence retains min semantics.
  EXPECT_EQ(recovery::evaluateOperationalSupport(e).status,recovery::State::RECUT_REQUIRED);
}

TEST(KerfOperationalVerdict, GapWeightedConsumerRetainsInteriorNoGapAndMissingGapIntervals) {
  recovery::Evidence e;e.use_kerf_support=true;e.cut_id="cut";e.required_segments={"web"};
  hb_robot_interfaces::msg::KerfIdentification id;id.cut_id="cut";id.feature_id="web";
  id.source_plan_id="actual";id.source_execution_version=8;id.inspection_id=42;id.frames=3;
  id.acceptance_threshold=.8;id.laser_complete=true;id.support_policy="gap_weighted";id.gap_weight=.8;
  for(int i=0;i<5;++i) {
    hb_robot_interfaces::msg::KerfIdentificationBin b;b.s0=i/5.;b.s1=(i+1)/5.;
    b.process_coverage=b.process_support=1;b.gap_support=(i==1 || i==3)?0.:1.;
    b.gap_coverage=i==3?0.:1.;b.combined_support=.8*b.gap_support+.2;
    b.verdict=i==1?b.NO_SUPPORT:i==3?b.UNKNOWN:b.KERF;
    if(i==3) b.gap_support=NAN;
    id.bins.push_back(b);
  }
  e.identifications={id};auto verdict=recovery::evaluateOperationalSupport(e);
  ASSERT_EQ(verdict.status,recovery::State::RECUT_REQUIRED);ASSERT_EQ(verdict.residuals.size(),2u);
  EXPECT_DOUBLE_EQ(verdict.residuals[0].s0,.2);EXPECT_DOUBLE_EQ(verdict.residuals[0].s1,.4);
  EXPECT_DOUBLE_EQ(verdict.residuals[1].s0,.6);EXPECT_DOUBLE_EQ(verdict.residuals[1].s1,.8);
  // A green enum cannot override the consumer's independent score evaluation.
  e.identifications[0].bins[1].verdict=1;
  EXPECT_EQ(recovery::evaluateOperationalSupport(e).residuals.size(),2u);
  e.identifications[0].bins[1].combined_support=1.;
  EXPECT_EQ(recovery::evaluateOperationalSupport(e).reason,"weighted_support_score_mismatch");
  e.identifications[0]=id;e.identifications[0].support_policy="typo";
  EXPECT_EQ(recovery::evaluateOperationalSupport(e).reason,"invalid_support_policy");
  e.identifications[0]=id;e.identifications[0].gap_weight=NAN;
  EXPECT_EQ(recovery::evaluateOperationalSupport(e).reason,"invalid_support_policy");
}

TEST(LocalCutRecovery, ExplicitNominalFallbackIsAcceptedButUnapprovedStationIsNot) {
  auto c=interruptedLocalFeature();c->batch_interrupted=false;c->execution_uncertain=false;
  c->plan_id="nominal";c->recovery_feature="web";
  Relocalize::Result result;result.success=true;result.plan_id="global_approved";
  auto& measured=result.local_context;measured.context_id="station";
  measured.source_plan_id="nominal";measured.cut_id=c->cut_id;measured.feature_id="web";measured.baseline=c->state;
  measured.localized=false;measured.nominal_fallback_approved=true;
  EXPECT_TRUE(applyLocalCutResult(c,result));
  EXPECT_EQ(c->plan_id,"global_approved");EXPECT_FALSE(c->local_contexts.at("web").localized);
  EXPECT_TRUE(c->local_contexts.at("web").nominal_fallback_approved);
}

TEST(LocalCutRecovery, ConfirmedPreIgnitionFailureReturnsUncutFeatureAfterRecovery) {
  auto c=interruptedLocalFeature();
  Cut::Result r;r.plan_id="adjusted";r.executed=true;r.interrupted=true;
  r.pre_ignition_failure=true;r.execution_version=42;
  EXPECT_TRUE(recordOriginalCutExecution(c,r));
  EXPECT_FALSE(c->feature_recovery["web"].original_executed);
  EXPECT_EQ(c->feature_recovery["web"].last_motion_epoch,42u);
  ASSERT_TRUE(markFeatureRecovered(c));
  EXPECT_TRUE(c->precut_recovered);EXPECT_FALSE(featureReadyForInspection(c));
  EXPECT_EQ(c->feature_plans.front().plan_id,"nominal");
  EXPECT_EQ(c->feature_plans.front().status,Context::FeaturePlanEntry::Status::Ready);
}
TEST(LocalCutRecovery, MissingIgnitionProofOrPriorCutStillRequiresInspection) {
  for(bool prior:{false,true}) {
    auto c=interruptedLocalFeature(prior);
    Cut::Result r;r.plan_id="adjusted";r.executed=true;r.interrupted=true;
    r.pre_ignition_failure=prior;r.execution_version=43;
    EXPECT_FALSE(recordOriginalCutExecution(c,r));
    EXPECT_TRUE(c->feature_recovery["web"].original_executed);
    ASSERT_TRUE(markFeatureRecovered(c));EXPECT_TRUE(featureReadyForInspection(c));
    EXPECT_FALSE(c->precut_recovered);
  }
}
TEST(ResidualBatch, ApprovalProvenanceSurvivesClearingInspectionEvidence) {
  recovery::FeatureRecoveryState f;
  recovery::Interval a,b;a.segment_id=b.segment_id="web";a.s0=.1;a.s1=.2;b.s0=.21;b.s1=.3;
  f.residual_batch_sources={a,b};f.residual_batch_feature_length_m=.1;
  auto merged=a;merged.s1=.3;f.planned_interval=merged;
  f.evidence={};f.verdict={};
  const auto label=recovery::describeCutIntervals(std::vector<recovery::Interval>{f.planned_interval},
      &f.residual_batch_sources,f.residual_batch_feature_length_m);
  EXPECT_NE(label.find("merged from 2 residuals"),std::string::npos);
  EXPECT_NE(label.find("20.0 mm"),std::string::npos);
}
