#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/action_node.h>
#include <gtest/gtest.h>
#include "hb_robot_task_planner/for_each_pending.hpp"
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace {
using Status = BT::NodeStatus;
using Interval = std::pair<double,double>;

// Models the server-side approval wait: one permit belongs to one dispatch,
// remains RUNNING while withheld, and is never reused by the following recut.
class ApprovedRecut : public BT::StatefulActionNode {
public:
  ApprovedRecut(const std::string& name,const BT::NodeConfiguration& config,
                std::function<void()> start,std::function<Status()> poll,
                std::function<void()> cancel)
      : StatefulActionNode(name,config),start_(start),cancel_(cancel),poll_(poll) {}
  static BT::PortsList providedPorts() { return {}; }
  Status onStart() override { start_();return poll_(); }
  Status onRunning() override { return poll_(); }
  void onHalted() override { cancel_(); }
private:
  std::function<void()> start_,cancel_;
  std::function<Status()> poll_;
};

struct Scenario {
  BT::BehaviorTreeFactory factory;
  std::map<std::string,int> calls;
  std::vector<std::vector<Interval>> observations{{{0,.05},{.79,1}},{{.79,1}}, {}};
  std::vector<Interval> remaining,selected;
  bool original_done=false,accepted=false,waiting=false,permit=false;
  int executed=0,approval_windows=0,cancellations=0;
  std::string fail;

  explicit Scenario(bool recovered) : original_done(recovered) {
    for(const std::string name:{"InspectProfile","AwaitPlanningReference","WorkpiecePoseValid",
        "CaptureCutEnvironment","PlanCut","SelectRecoveryFeature","AwaitExecutionReady",
        "CutLocalizationReady","RelocalizeCut","ExecuteCut","FeatureReadyForInspection",
        "InspectKerf","ValidateKerf","KerfAccepted","ResidualDetected","PlanRecut",
        "AllActiveFeaturesAccepted","CutFeatureInterrupted","AwaitTorchFaultClear",
        "RecoverCut","ReturnDeferredFeatureHome","MarkFeatureRecoveryPendingInspection"}) {
      factory.registerSimpleAction(name,[this,name](BT::TreeNode&) {
        ++calls[name];
        if(name==fail) return Status::FAILURE;
        if(name=="ExecuteCut") original_done=true;
        if(name=="FeatureReadyForInspection") return original_done?Status::SUCCESS:Status::FAILURE;
        if(name=="InspectKerf") {
          remaining=observations.at(static_cast<std::size_t>(executed));
          // The result only becomes accepted after ValidateKerf.
          accepted=false;
        }
        if(name=="ValidateKerf") accepted=remaining.empty();
        if(name=="KerfAccepted" || name=="AllActiveFeaturesAccepted")
          return accepted?Status::SUCCESS:Status::FAILURE;
        if(name=="ResidualDetected") return remaining.empty()?Status::FAILURE:Status::SUCCESS;
        if(name=="PlanRecut") {
          if(remaining.empty()) return Status::FAILURE;
          selected.push_back(remaining.front());
          EXPECT_EQ(calls["InspectKerf"],executed+1);
          EXPECT_EQ(calls["ValidateKerf"],executed+1);
          EXPECT_FALSE(permit); // No carried-over approval from the last cut.
        }
        return Status::SUCCESS;
      });
    }
    for(const std::string name:{"ForEachRecoveryFeature","ForEachResidual"})
      factory.registerBuilder<hb_robot_task_planner::ForEachPending>(name,
        [this](const auto& instance,const auto& config) {
          return std::make_unique<hb_robot_task_planner::ForEachPending>(instance,config,
              [this]{return !accepted;});
        });
    factory.registerBuilder<ApprovedRecut>("ExecuteRecut",
        [this](const auto& name,const auto& config) {
          return std::make_unique<ApprovedRecut>(name,config,[this] {
            ++approval_windows;waiting=true;
          },[this] {
            if(!permit) return Status::RUNNING;
            permit=false;waiting=false;
            if(fail=="ExecuteRecut") return Status::FAILURE;
            ++executed;accepted=false;
            return Status::SUCCESS;
          },[this] { ++cancellations;waiting=false;permit=false; });
        });
    factory.registerBehaviorTreeFromFile(recovered?RECOVERED_TREE:INDEPENDENT_TREE);
  }
  BT::Tree tree(bool recovered) {
    return factory.createTree(recovered?"RecoveredFeatureInspection":"IndependentRecovery");
  }
};

TEST(ResidualLoop, BothEntryTreesReinspectAndRequireApprovalForEveryResidual) {
  for(bool recovered:{false,true}) {
    Scenario s(recovered);auto tree=s.tree(recovered);
    for(int i=0;i<4;++i) EXPECT_EQ(tree.tickRoot(),Status::RUNNING);
    ASSERT_TRUE(s.waiting);EXPECT_EQ(s.approval_windows,1);EXPECT_EQ(s.executed,0);
    ASSERT_EQ(s.selected.size(),1u);EXPECT_EQ(s.selected[0],Interval(0,.05));
    s.permit=true;
    for(int i=0;i<4;++i) EXPECT_EQ(tree.tickRoot(),Status::RUNNING);
    ASSERT_TRUE(s.waiting);EXPECT_EQ(s.approval_windows,2);EXPECT_EQ(s.executed,1);
    ASSERT_EQ(s.selected.size(),2u);EXPECT_EQ(s.selected[1],Interval(.79,1));
    EXPECT_EQ(s.calls["InspectKerf"],2);
    s.permit=true;
    auto status=Status::RUNNING;
    for(int i=0;i<10 && status==Status::RUNNING;++i) status=tree.tickRoot();
    EXPECT_EQ(status,Status::SUCCESS);EXPECT_EQ(s.executed,2);
    EXPECT_EQ(s.calls["InspectKerf"],3);EXPECT_EQ(s.calls["ValidateKerf"],3);
    EXPECT_EQ(s.calls["SelectRecoveryFeature"],1);
    EXPECT_EQ(s.calls["PlanCut"],recovered?0:1);
    EXPECT_EQ(s.calls["ExecuteCut"],recovered?0:1);
  }
}

TEST(DeferredReturn, DedicatedTreeCannotSelectOrInspectTheNextFeature) {
  Scenario s(true);auto tree=s.factory.createTree("DeferredFeatureReturn");
  EXPECT_EQ(tree.tickRoot(),Status::SUCCESS);
  EXPECT_EQ(s.calls["AwaitTorchFaultClear"],1);EXPECT_EQ(s.calls["ReturnDeferredFeatureHome"],1);
  EXPECT_EQ(s.calls["SelectRecoveryFeature"],0);EXPECT_EQ(s.calls["InspectKerf"],0);
  Scenario blocked(true);blocked.fail="AwaitTorchFaultClear";
  auto failed=blocked.factory.createTree("DeferredFeatureReturn");
  EXPECT_EQ(failed.tickRoot(),Status::FAILURE);
  EXPECT_EQ(blocked.calls["ReturnDeferredFeatureHome"],0);EXPECT_EQ(blocked.calls["SelectRecoveryFeature"],0);
}

TEST(ResidualLoop, InitiallyAcceptedFeatureDoesNotRequestRecut) {
  for(bool recovered:{false,true}) {
    Scenario s(recovered);s.observations={{}};auto tree=s.tree(recovered);
    auto status=Status::RUNNING;
    for(int i=0;i<10 && status==Status::RUNNING;++i) status=tree.tickRoot();
    EXPECT_EQ(status,Status::SUCCESS);EXPECT_EQ(s.approval_windows,0);
    EXPECT_EQ(s.calls["PlanRecut"],0);EXPECT_EQ(s.calls["InspectKerf"],1);
  }
}

TEST(ResidualLoop, UnchangedResidualCanBeRetriedButRequiresAnotherApproval) {
  Scenario s(false);s.observations={{{.79,1}},{{.79,1}}, {}};auto tree=s.tree(false);
  EXPECT_EQ(tree.tickRoot(),Status::RUNNING);s.permit=true;
  for(int i=0;i<4;++i) EXPECT_EQ(tree.tickRoot(),Status::RUNNING);
  EXPECT_EQ(s.executed,1);EXPECT_EQ(s.approval_windows,2);EXPECT_TRUE(s.waiting);
  ASSERT_EQ(s.selected.size(),2u);EXPECT_EQ(s.selected[0],s.selected[1]);
}

TEST(ResidualLoop, PlanningMotionAndReinspectionFailuresAreNotAutomaticallyRetried) {
  for(bool recovered:{false,true}) for(const std::string failure:{"PlanRecut","ExecuteRecut","InspectKerf","ValidateKerf"}) {
    Scenario s(recovered);auto tree=s.tree(recovered);
    if(failure=="PlanRecut") s.fail=failure;
    auto status=tree.tickRoot();
    if(failure!="PlanRecut") { s.fail=failure;s.permit=true;status=tree.tickRoot(); }
    EXPECT_EQ(status,Status::FAILURE)<<failure;
    EXPECT_EQ(s.calls["PlanRecut"],1)<<failure;
    EXPECT_LE(s.approval_windows,1)<<failure;
    EXPECT_LE(s.executed,1)<<failure;
  }
}

TEST(ResidualLoop, HaltingPendingApprovalDoesNotExecuteOrPlanNextInterval) {
  Scenario s(false);auto tree=s.tree(false);
  EXPECT_EQ(tree.tickRoot(),Status::RUNNING);ASSERT_TRUE(s.waiting);
  tree.haltTree();
  EXPECT_EQ(s.cancellations,1);EXPECT_EQ(s.executed,0);EXPECT_FALSE(s.waiting);
  EXPECT_EQ(s.calls["PlanRecut"],1);EXPECT_FALSE(s.permit);
}
}  // namespace
