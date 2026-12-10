#include <gtest/gtest.h>
#include <set>
#include <tuple>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include "hb_robot_skills/motion/guided_transit_bridge.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"

using namespace hb_robot_skills::motion;

class GuidedTransitBridgeTest : public ::testing::Test {
protected:
  moveit::core::RobotModelPtr model;
  void SetUp() override {
    auto urdf = urdf::parseURDF(R"(
      <robot name="bridge"><link name="base"/><link name="tip"/>
      <joint name="joint" type="revolute"><parent link="base"/><child link="tip"/>
      <axis xyz="0 0 1"/><limit lower="-6.28" upper="6.28" effort="10" velocity="1"/>
      </joint></robot>)");
    ASSERT_TRUE(urdf);
    auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf->initString(*urdf, R"(
      <robot name="bridge"><group name="arm"><joint name="joint"/></group></robot>)"));
    model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  }
  moveit::core::RobotState state(double q) const {
    moveit::core::RobotState s(model); s.setToDefaultValues();
    s.setVariablePosition("joint", q); s.update(); return s;
  }
  MoveGroup::Plan path(std::initializer_list<double> positions) const {
    MoveGroup::Plan p;
    moveit::core::robotStateToRobotStateMsg(state(*positions.begin()), p.start_state_);
    p.trajectory_.joint_trajectory.joint_names = {"joint"};
    for (double q : positions) {
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions = {q}; p.trajectory_.joint_trajectory.points.push_back(point);
    }
    return p;
  }
  std::optional<MoveGroup::Plan> assemble(const MoveGroup::Plan& bridge,
      const TransitValidator& validator = {}) const {
    std::string error;
    return assembleGuidedTransit(state(0), state(1), "arm",
        {path({0,.2}), path({.2,.4}), bridge, path({.6,.8}), path({.8,1})},
        .1, .1, validator, error);
  }
};

TEST_F(GuidedTransitBridgeTest, RetainsBothFrontiersAndEveryIntermediateWaypoint) {
  const auto result = assemble(path({.4,.5,.6}));
  ASSERT_TRUE(result);
  const auto& points = result->trajectory_.joint_trajectory.points;
  const std::vector<double> expected{0,.2,.4,.5,.6,.8,1};
  ASSERT_EQ(points.size(), expected.size());
  double last = -1;
  for (std::size_t i=0; i<points.size(); ++i) {
    EXPECT_DOUBLE_EQ(points[i].positions[0], expected[i]);
    double t = points[i].time_from_start.sec + points[i].time_from_start.nanosec*1e-9;
    EXPECT_GT(t, last); last=t;
    ASSERT_EQ(points[i].velocities.size(), 1u);
    EXPECT_LE(std::abs(points[i].velocities[0]), .1+1e-6);
  }
  EXPECT_NEAR(points.front().velocities[0], 0, 1e-9);
  EXPECT_NEAR(points.back().velocities[0], 0, 1e-9);
}

TEST_F(GuidedTransitBridgeTest, RejectsBridgeThatDoesNotStartAtRetainedFrontier) {
  EXPECT_FALSE(assemble(path({.45,.6})));
}
TEST_F(GuidedTransitBridgeTest, RejectsBridgeThatDoesNotReachRetainedBackFrontier) {
  EXPECT_FALSE(assemble(path({.4,.55})));
}
TEST_F(GuidedTransitBridgeTest, RejectsBoundViolationAndNonfiniteCoordinates) {
  EXPECT_FALSE(assemble(path({.4,7.0,.6})));
  auto malformed=path({.4,.5,.6});
  malformed.trajectory_.joint_trajectory.points[1].positions[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(assemble(malformed));
}
TEST_F(GuidedTransitBridgeTest, RejectsMissingOrMalformedJointData) {
  auto malformed=path({.4,.6});
  malformed.trajectory_.joint_trajectory.joint_names={"different_joint"};
  EXPECT_FALSE(assemble(malformed));
  malformed=path({.4,.6}); malformed.trajectory_.joint_trajectory.points[0].positions.clear();
  EXPECT_FALSE(assemble(malformed));
}
TEST_F(GuidedTransitBridgeTest, AppliesValidatorToCompleteRouteIncludingRetainedLegs) {
  bool checked=false;
  auto result=assemble(path({.4,.6}), [&](const auto& full) {
    checked=true;
    EXPECT_DOUBLE_EQ(full.trajectory_.joint_trajectory.points.front().positions[0],0);
    EXPECT_DOUBLE_EQ(full.trajectory_.joint_trajectory.points.back().positions[0],1);
    // A retained segment is no longer authorized by the scene/application.
    return false;
  });
  EXPECT_TRUE(checked); EXPECT_FALSE(result);
}
TEST_F(GuidedTransitBridgeTest, RrtFailureStillTriesBitrrtWithSameRetainedLegs) {
  std::vector<std::string> attempts; std::string selected;
  auto result=selectGuidedSamplingBridge(4,[&](const auto& choice)->std::optional<MoveGroup::Plan> {
    attempts.push_back(choice.id);
    if (attempts.size()==1) return {};
    return path({.4,.5,.6});
  },[&](const auto& bridge){return assemble(bridge);},selected);
  ASSERT_TRUE(result); ASSERT_EQ(attempts.size(),2u);
  EXPECT_EQ(attempts[0],"RRTConnectkConfigDefault");
  EXPECT_EQ(selected,"BiTRRTkConfigDefault");
  EXPECT_EQ(result->trajectory_.joint_trajectory.points.size(),7u);
}
TEST_F(GuidedTransitBridgeTest, InvalidBridgeDoesNotMaskValidSecondAlternative) {
  int calls=0; std::string selected;
  auto result=selectGuidedSamplingBridge(4,[&](const auto&)->std::optional<MoveGroup::Plan> {
    return ++calls==1 ? path({.45,.6}) : path({.4,.6});
  },[&](const auto& bridge){return assemble(bridge);},selected);
  ASSERT_TRUE(result); EXPECT_EQ(selected,"BiTRRTkConfigDefault");
}
TEST_F(GuidedTransitBridgeTest, ComparesBothAndChoosesLowerWholeRouteTravel) {
  int calls=0; std::string selected;
  auto result=selectGuidedSamplingBridge(4,[&](const auto&)->std::optional<MoveGroup::Plan> {
    return ++calls==1 ? path({.4,-.1,.6}) : path({.4,.5,.6});
  },[&](const auto& bridge){return assemble(bridge);},selected);
  ASSERT_TRUE(result); EXPECT_EQ(calls,2); EXPECT_EQ(selected,"BiTRRTkConfigDefault");
  EXPECT_NEAR(guidedRouteCost(*result),3.0,1e-12);
}
TEST_F(GuidedTransitBridgeTest, NoPartialProgressLeavesDirectSearchToOuterPortfolio) {
  int calls=0; std::string selected;
  auto result=selectGuidedSamplingBridge(0,[&](const auto&)->std::optional<MoveGroup::Plan> {
    ++calls; return path({0,1});
  },[&](const auto& p){return std::optional<MoveGroup::Plan>(p);},selected);
  EXPECT_FALSE(result); EXPECT_EQ(calls,0);
}
TEST_F(GuidedTransitBridgeTest, CancellationIsPropagatedWithoutAnotherPlannerCall) {
  int calls=0; std::string selected;
  EXPECT_THROW(selectGuidedSamplingBridge(4,[&](const auto&)->std::optional<MoveGroup::Plan> {
    ++calls; throw PlanningInterrupted(PlanningInterrupted::Reason::Canceled,"test");
  },[&](const auto& p){return assemble(p);},selected),PlanningInterrupted);
  EXPECT_EQ(calls,1);
}
TEST_F(GuidedTransitBridgeTest, BothInvalidBridgesReturnNoUncheckedRoute) {
  std::string selected;
  EXPECT_FALSE(selectGuidedSamplingBridge(4,[&](const auto&)->std::optional<MoveGroup::Plan> {
    return path({.4,.55});
  },[&](const auto& p){return assemble(p);},selected));
  EXPECT_TRUE(selected.empty());
}
TEST_F(GuidedTransitBridgeTest, ComparisonDeadlinePreservesAlreadyValidatedRoute) {
  int calls=0; std::string selected;
  const auto result=selectGuidedSamplingBridge(4,[&](const auto&)->std::optional<MoveGroup::Plan> {
    if (++calls==2) throw PlanningInterrupted(PlanningInterrupted::Reason::Deadline,"comparison");
    return path({.4,.6});
  },[&](const auto& p){return assemble(p);},selected);
  ASSERT_TRUE(result); EXPECT_EQ(calls,2); EXPECT_EQ(selected,"RRTConnectkConfigDefault");
}
TEST_F(GuidedTransitBridgeTest, DeadlineWithoutValidatedBridgeReturnsNoRoute) {
  int calls=0; std::string selected;
  const auto result=selectGuidedSamplingBridge(4,[&](const auto&)->std::optional<MoveGroup::Plan> {
    ++calls; throw PlanningInterrupted(PlanningInterrupted::Reason::Deadline,"bridge");
  },[&](const auto& p){return assemble(p);},selected);
  EXPECT_FALSE(result); EXPECT_EQ(calls,1); EXPECT_TRUE(selected.empty());
}

TEST(GuidedSampling, BothLateralDirectionsAreVisitedBeforeSmallIkBudgetExpires) {
  const auto center=guidedSampleFactors(0,true);
  const auto left=guidedSampleFactors(1,true);
  const auto right=guidedSampleFactors(2,true);
  EXPECT_DOUBLE_EQ(center.lateral,0.0);
  EXPECT_DOUBLE_EQ(left.lateral,1.0);
  EXPECT_DOUBLE_EQ(right.lateral,-1.0);
  EXPECT_DOUBLE_EQ(center.alpha,left.alpha);
  EXPECT_DOUBLE_EQ(center.alpha,right.alpha);
  EXPECT_DOUBLE_EQ(center.lift,left.lift);
}

TEST(GuidedSampling, InterleavingRetainsAllOriginalPositions) {
  using Key=std::tuple<double,double,double>;
  std::set<Key> original,interleaved;
  for(unsigned i=0;i<27;++i) {
    const auto a=guidedSampleFactors(i,false),b=guidedSampleFactors(i,true);
    original.emplace(a.alpha,a.lift,a.lateral);
    interleaved.emplace(b.alpha,b.lift,b.lateral);
  }
  EXPECT_EQ(original.size(),27u);
  EXPECT_EQ(original,interleaved);
}

TEST_F(GuidedTransitBridgeTest, ConfiguredBridgeBudgetsReachBothFallbackPlanners) {
  std::vector<double> budgets;std::string selected;
  const auto result=selectGuidedSamplingBridge(4,[&](const auto& choice)->std::optional<MoveGroup::Plan> {
    budgets.push_back(choice.time_s);
    return {};
  },[&](const auto& p){return assemble(p);},selected,4.0,5.0);
  EXPECT_FALSE(result);
  EXPECT_EQ(budgets,(std::vector<double>{4.0,5.0}));
}
