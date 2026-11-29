// Exercise the actual ledger transitions, without starting ROS or motion nodes.
#define HB_ROBOT_BT_STATE_TEST
#include "../src/bt_executor.cpp"
#include <gtest/gtest.h>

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
  return c;
}

TEST(LocalCutRecovery, UncutFeatureReturnsToNominalWithoutInventingExecution) {
  auto c=interruptedLocalFeature();ASSERT_TRUE(markFeatureRecovered(c));
  EXPECT_EQ(c->feature_plans.front().status,Context::FeaturePlanEntry::Status::Ready);
  EXPECT_EQ(c->feature_plans.front().plan_id,"nominal");
  const auto& f=c->feature_recovery.at("web");
  EXPECT_FALSE(f.original_executed);EXPECT_EQ(f.last_motion_epoch,0u);
  EXPECT_TRUE(c->local_contexts.empty());EXPECT_TRUE(c->precut_returned_home);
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
  EXPECT_TRUE(featureReadyForInspection(c));EXPECT_FALSE(c->precut_returned_home);
}

TEST(LocalCutRecovery, UnconfirmedHomeCannotResetUncutFeature) {
  auto c=interruptedLocalFeature();c->recovery_home_reached=false;
  EXPECT_FALSE(markFeatureRecovered(c));EXPECT_TRUE(c->batch_interrupted);
  EXPECT_EQ(c->feature_plans.front().status,Context::FeaturePlanEntry::Status::Interrupted);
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

TEST(LocalCutRecovery, FailureBetweenStationAndExecuteStillRequiresReturnHome) {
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
    for(const std::string name:{"InspectProfile","AwaitPlanningReference","WorkpiecePoseValid",
        "CaptureCutEnvironment","PlanCut","SelectRecoveryFeature","AwaitExecutionReady",
        "CutLocalizationReady","RelocalizeCut","ExecuteCut","FeatureReadyForInspection",
        "InspectKerf","ValidateKerf","KerfVerified","ResidualDetected","PlanRecut",
        "ExecuteRecut","AllActiveFeaturesVerified"}) {
      factory.registerSimpleAction(name,[&,name](BT::TreeNode&) {
        calls.push_back(name);bool ok=true;
        if(name=="CutLocalizationReady") ok=localized;
        if(name=="RelocalizeCut") {ok=successful;localized=successful;}
        if(name=="ExecuteCut") {EXPECT_TRUE(localized);executed=true;}
        if(name=="FeatureReadyForInspection") ok=executed;
        if(name=="KerfVerified") ok=verified;
        if(name=="PlanRecut") localized=!enabled;
        if(name=="ExecuteRecut") {EXPECT_TRUE(localized);verified=true;}
        return ok?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
      });
    }
    factory.registerBuilder<hb_robot_task_planner::ForEachPending>("ForEachRecoveryFeature",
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
