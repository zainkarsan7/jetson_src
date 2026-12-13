#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include "hb_robot_skills/motion/flange_lead_in.hpp"
#include "hb_robot_skills/motion/flange_tail.hpp"
#include "hb_robot_skills/motion/flange_retry.hpp"
#include "hb_robot_skills/motion/saved_home_route.hpp"
#include "hb_robot_skills/motion/feature_process_params.hpp"
#include <map>
using namespace hb_robot_skills::motion;
namespace {
auto model() {
  auto u=urdf::parseURDF(R"(<robot name="test"><link name="base"/><link name="torch"/>
    <joint name="travel" type="prismatic"><parent link="base"/><child link="torch"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>)");
  auto s=std::make_shared<srdf::Model>();s->initString(*u,R"(<robot name="test"><group name="arm"><chain base_link="base" tip_link="torch"/></group></robot>)");
  return std::make_shared<moveit::core::RobotModel>(u,s);
}
ResidualPlan path(std::initializer_list<double> positions) {
  ResidualPlan plan;plan.trajectory_.joint_trajectory.joint_names={"travel"};
  auto m=model();moveit::core::RobotState state(m);state.setToDefaultValues();state.setVariablePosition("travel",*positions.begin());state.update();
  moveit::core::robotStateToRobotStateMsg(state,plan.start_state_);
  for(double q:positions) {trajectory_msgs::msg::JointTrajectoryPoint p;p.positions={q};p.velocities={0};p.accelerations={0};
    p.time_from_start=rclcpp::Duration::from_seconds(plan.trajectory_.joint_trajectory.points.size());plan.trajectory_.joint_trajectory.points.push_back(p);}
  return plan;
}
ExecutableCut cut() {
  ExecutableCut c;c.parameters.flange_lead_in_m=.003;c.parameters.flange_back_cut_m=.003;c.process.approach=path({-.01,0});c.process.cut=path({0,.01,.06,.1});c.process.retract=path({.1,.11});return c;
}

struct RetryPlan {
  struct Versions {unsigned geometry_version=1,pose_version=2,scene_version=3;
    std::string scene_id="scene",cut_environment_id="environment";} versions;
  struct Interval {std::string segment_id;double s0=0,s1=1;};
  struct Executable {std::vector<ExecutableCut> cuts;} executable;
  std::string cut_id="cut";bool consumed=false;
  std::vector<Interval> intervals;
};
}
TEST(FlangeRetry, ConsumedDescendantSpendsRetryWithoutChangingGeometryParent) {
  RetryPlan parent;auto c=cut();c.name="top_flange";parent.executable.cuts={c};
  auto used=parent;used.executable.cuts[0].flange_retry_used=true;
  std::map<std::string,RetryPlan> plans{{"original",parent},{"attempt",used}};
  EXPECT_FALSE(flangeRetrySpent(plans,parent,"top_flange"));
  plans["attempt"].consumed=true;
  EXPECT_TRUE(flangeRetrySpent(plans,parent,"top_flange"));
  EXPECT_FALSE(flangeRetrySpent(plans,parent,"bottom_flange"));
  EXPECT_FALSE(flangeRetrySpent(plans,parent,"left_web"));
  plans["attempt"].versions.pose_version++;
  EXPECT_FALSE(flangeRetrySpent(plans,parent,"top_flange"));
}
TEST(SavedHomeRoute, KeepsSuffixAndRejectsDifferentBranchOrHome) {
  auto m=model();auto saved=path({.4,.3,.2,.1,0.});
  moveit::core::RobotState actual(m),home(m);actual.setToDefaultValues();home.setToDefaultValues();
  actual.setVariablePosition("travel",.205);actual.update();home.update();
  auto suffix=savedReturnSuffix(saved,actual,home,m->getJointModelGroup("arm"));
  ASSERT_TRUE(suffix);const auto& p=suffix->trajectory_.joint_trajectory.points;
  ASSERT_EQ(p.size(),4u);EXPECT_DOUBLE_EQ(p.front().positions[0],.205);
  EXPECT_DOUBLE_EQ(p[1].positions[0],.2);EXPECT_DOUBLE_EQ(p.back().positions[0],0.);
  auto timed=retimeResidualTrajectory(*suffix,m,"arm","torch",.1,.1,.1);
  EXPECT_EQ(timed.trajectory_.joint_trajectory.points.size(),4u);
  home.setVariablePosition("travel",.1);home.update();
  EXPECT_FALSE(savedReturnSuffix(saved,actual,home,m->getJointModelGroup("arm")));
  home.setVariablePosition("travel",0);home.update();
  actual.setVariablePosition("travel",6.28);actual.update();
  EXPECT_FALSE(savedReturnSuffix(saved,actual,home,m->getJointModelGroup("arm")));
  actual.setVariablePosition("travel",.25);actual.update();
  EXPECT_FALSE(savedReturnSuffix(saved,actual,home,m->getJointModelGroup("arm")));
}
TEST(FlangeEntry, BacktrackThenFullTraversePreservesCanonicalAndReversalStop) {
  auto c=cut();const auto original=c.process.cut.trajectory_;
  ASSERT_TRUE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1));
  EXPECT_NEAR(c.applied_flange_lead_in_m,.003,1e-12);
  const auto& p=c.process.cut.trajectory_.joint_trajectory.points;
  EXPECT_NEAR(p.front().positions[0],.003,1e-12);EXPECT_DOUBLE_EQ(p.back().positions[0],.1);
  ASSERT_GE(p.size(),5u);EXPECT_DOUBLE_EQ(p[1].positions[0],0);EXPECT_NEAR(p[1].velocities[0],0,1e-12);
  EXPECT_NEAR(c.process.approach.trajectory_.joint_trajectory.points.back().positions[0],.003,1e-12);
  for(size_t i=1;i<p.size();++i) {
    const double dt=(rclcpp::Duration(p[i].time_from_start)-rclcpp::Duration(p[i-1].time_from_start)).seconds();
    ASSERT_GT(dt,0);EXPECT_LE(std::abs(p[i].positions[0]-p[i-1].positions[0])/dt,.008+1e-9);
  }
  EXPECT_FALSE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1));
  restoreCanonicalCut(c);EXPECT_EQ(c.process.cut.trajectory_,original);EXPECT_FALSE(c.canonical_process);
}
TEST(FlangeEntry, WebAndDisabledModeDoNotChangeAnyPath) {
  auto c=cut();const auto original=c.process.cut.trajectory_;
  EXPECT_FALSE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Web,model(),"arm","torch",.1,.1));
  EXPECT_EQ(c.process.cut.trajectory_,original);EXPECT_FALSE(c.canonical_process);
  c.parameters.flange_lead_in_m=0;
  EXPECT_FALSE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1));
}

TEST(ResidualRetry, BothFeatureTypesKeepFirstTraverseAndRetryForwardOnly) {
  for(const auto type:{hb_perception::ProfileCutFeatureType::Flange,hb_perception::ProfileCutFeatureType::Web}) {
    auto c=cut();c.residual_arc_retry=true;c.parameters.flange_lead_in_m=.008;
    const auto original=c.process.cut.trajectory_;
    ASSERT_TRUE(addResidualArcRetry(c,model(),"arm","torch",.1,.1));
    EXPECT_FALSE(addFlangeLeadIn(c,type,model(),"arm","torch",.1,.1));
    EXPECT_EQ(c.process.cut.trajectory_,original);EXPECT_FALSE(c.flange_backtrack);
    ASSERT_TRUE(c.flange_reentry_forward);
    const auto& p=c.flange_reentry_forward->trajectory_.joint_trajectory.points;
    EXPECT_NEAR(p.front().positions[0],.001,1e-12);EXPECT_NEAR(p.back().positions[0],.1,1e-12);
    for(size_t i=1;i<p.size();++i) EXPECT_GT(p[i].positions[0],p[i-1].positions[0]);
    EXPECT_FALSE(addResidualArcRetry(c,model(),"arm","torch",.1,.1));
  }
}

TEST(ResidualRetry, TinyIntervalClampsEntryAndUsesCheckedPathForRetryAndExit) {
  auto c=cut();c.residual_arc_retry=true;c.process.cut=path({.04,.0403,.0408});
  auto m=model();ASSERT_TRUE(addResidualArcRetry(c,m,"arm","torch",.1,.1));
  EXPECT_NEAR(c.applied_flange_reentry_m,.0004,1e-12);
  moveit::core::RobotState actual(m);actual.setToDefaultValues();
  actual.setVariablePosition("travel",.0406);actual.update();
  for(bool exit:{false,true}) {
    const auto connection=residualArcConnection(c,actual,m,"arm","torch",.1,.1,exit);
    const auto& p=connection.trajectory_.joint_trajectory.points;
    EXPECT_NEAR(p.front().positions[0],.0406,1e-12);
    EXPECT_NEAR(p.back().positions[0],exit?.0408:.0404,1e-12);
    for(size_t i=1;i<p.size();++i) {
      EXPECT_GE(p[i].positions[0],.04);EXPECT_LE(p[i].positions[0],.0408);
      EXPECT_GT(rclcpp::Duration(p[i].time_from_start).seconds(),rclcpp::Duration(p[i-1].time_from_start).seconds());
    }
  }
  actual.setVariablePosition("travel",.0408);actual.update();
  EXPECT_NO_THROW(residualArcConnection(c,actual,m,"arm","torch",.1,.1,true));
  actual.setVariablePosition("travel",.06);actual.update();
  EXPECT_THROW(residualArcConnection(c,actual,m,"arm","torch",.1,.1,true),std::runtime_error);
}

TEST(FlangeEntry, ReentryIsOneMillimetreBeyondFirstPierceAndNeverBacktracks) {
  auto c=cut();
  ASSERT_TRUE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1));
  ASSERT_TRUE(c.flange_backtrack);ASSERT_TRUE(c.flange_reentry_forward);
  EXPECT_NEAR(c.applied_flange_lead_in_m,.003,1e-12);
  EXPECT_NEAR(c.applied_flange_reentry_m,.004,1e-12);
  const auto& p=c.flange_reentry_forward->trajectory_.joint_trajectory.points;
  EXPECT_NEAR(p.front().positions[0],.004,1e-12);EXPECT_NEAR(p.back().positions[0],.1,1e-12);
  for(size_t i=1;i<p.size();++i) EXPECT_GT(p[i].positions[0],p[i-1].positions[0]);
  c.flange_retry_used=true;restoreCanonicalCut(c);
  ASSERT_TRUE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1));
  EXPECT_FALSE(c.flange_reentry_forward); // Cannot re-arm from a copied consumed plan.
}
TEST(FlangeEntry, IndependentOffsetsAndDisableStayInsideFeature) {
  auto c=cut();c.parameters.flange_lead_in_m=.005;c.parameters.flange_back_cut_m=.002;
  c.parameters.flange_retry_extra_inboard_m=.0015;
  ASSERT_TRUE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1));
  EXPECT_NEAR(c.flange_backtrack->trajectory_.joint_trajectory.points.back().positions[0],.003,1e-12);
  EXPECT_NEAR(c.flange_forward->trajectory_.joint_trajectory.points.front().positions[0],.003,1e-12);
  EXPECT_NEAR(c.applied_flange_reentry_m,.0065,1e-12);
  restoreCanonicalCut(c);c.parameters.flange_back_cut_enabled=false;
  ASSERT_TRUE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1));
  EXPECT_FALSE(c.flange_backtrack);EXPECT_FALSE(c.flange_reentry_forward);
  EXPECT_NEAR(c.process.cut.trajectory_.joint_trajectory.points.front().positions[0],.005,1e-12);
  restoreCanonicalCut(c);c.parameters.flange_back_cut_enabled=true;c.parameters.flange_back_cut_m=.02;
  c.parameters.flange_retry_extra_inboard_m=0;
  ASSERT_TRUE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1));
  EXPECT_NEAR(c.flange_backtrack->trajectory_.joint_trajectory.points.back().positions[0],0,1e-12);
  EXPECT_FALSE(c.flange_reentry_forward);
  c=cut();c.process.cut=path({0,.001,.002});
  ASSERT_TRUE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1));
  EXPECT_NEAR(c.applied_flange_lead_in_m,.001,1e-12);
  EXPECT_FALSE(c.flange_reentry_forward); // 1 mm extra reaches endpoint: no automatic retry.
}
TEST(FlangeEntry, ReentryConnectionStartsAtMeasuredStopAndRejectsOtherBranch) {
  auto m=model();auto c=cut();
  ASSERT_TRUE(addFlangeLeadIn(c,hb_perception::ProfileCutFeatureType::Flange,m,"arm","torch",.1,.1));
  moveit::core::RobotState actual(m);actual.setToDefaultValues();actual.setVariablePosition("travel",.0006);actual.update();
  auto connection=flangeReentryConnection(c,actual,m,"arm","torch",.1,.1);
  const auto& p=connection.trajectory_.joint_trajectory.points;
  EXPECT_NEAR(p.front().positions[0],.0006,1e-12);EXPECT_NEAR(p.back().positions[0],.004,1e-12);
  for(size_t i=1;i<p.size();++i) EXPECT_GT(rclcpp::Duration(p[i].time_from_start).seconds(),rclcpp::Duration(p[i-1].time_from_start).seconds());
  actual.setVariablePosition("travel",.02);actual.update();
  EXPECT_THROW(flangeReentryConnection(c,actual,m,"arm","torch",.1,.1),std::runtime_error);
}

TEST(FeatureProcessSpeed, WebResidualKeepsFasterSpeedWithoutFlangeBacktrack) {
  CutProcessParams defaults;
  auto web = cut(), flange = cut();
  web.parameters = processParamsForFeature(defaults, hb_perception::ProfileCutFeatureType::Web, .015);
  flange.parameters = processParamsForFeature(defaults, hb_perception::ProfileCutFeatureType::Flange, .015);
  const auto original = web.process.cut.trajectory_;
  EXPECT_FALSE(addFlangeLeadIn(web, hb_perception::ProfileCutFeatureType::Web, model(), "arm", "torch", .1, .1));
  EXPECT_EQ(web.process.cut.trajectory_, original);
  EXPECT_DOUBLE_EQ(web.parameters.approach_vel_m_s, flange.parameters.approach_vel_m_s);
  EXPECT_DOUBLE_EQ(web.parameters.retract_vel_m_s, flange.parameters.retract_vel_m_s);

  // Residuals inherit the saved feature parameters, even if defaults change.
  auto residual = web;
  defaults.cut_speed_m_s = .005;
  const auto parts = splitResidualTrajectory(residual.process.cut, {0, .1, .6, 1}, .2, .8);
  const auto web_path = retimeResidualTrajectory(parts[1], model(), "arm", "torch", residual.parameters.cut_speed_m_s, .1, .1);
  const auto flange_path = retimeResidualTrajectory(parts[1], model(), "arm", "torch", flange.parameters.cut_speed_m_s, .1, .1);
  const auto& w = web_path.trajectory_.joint_trajectory.points;
  const auto& f = flange_path.trajectory_.joint_trajectory.points;
  ASSERT_GE(w.size(), 2u);
  ASSERT_GE(f.size(), 2u);
  EXPECT_DOUBLE_EQ(residual.parameters.cut_speed_m_s, .015);
  EXPECT_DOUBLE_EQ(flange.parameters.cut_speed_m_s, .008);
  EXPECT_NEAR(w.front().positions[0], .02, 1e-12);
  EXPECT_NEAR(w.back().positions[0], .08, 1e-12);
  EXPECT_LT(rclcpp::Duration(w.back().time_from_start).seconds(), rclcpp::Duration(f.back().time_from_start).seconds());
  for (size_t i = 1; i < w.size(); ++i) {
    const auto dt = (rclcpp::Duration(w[i].time_from_start) - rclcpp::Duration(w[i-1].time_from_start)).seconds();
    ASSERT_GT(dt, 0);
    EXPECT_LE(std::abs(w[i].positions[0] - w[i-1].positions[0]) / dt, .015 + 1e-9);
  }
}

TEST(FeatureProcessSpeed, IndependentOverridesLeaveUnknownOnDefaultSpeed) {
  CutProcessParams defaults;
  defaults.cut_speed_m_s = .009;
  EXPECT_DOUBLE_EQ(processParamsForFeature(defaults, hb_perception::ProfileCutFeatureType::Web, .012).cut_speed_m_s, .012);
  EXPECT_DOUBLE_EQ(processParamsForFeature(defaults, hb_perception::ProfileCutFeatureType::Flange, .012).cut_speed_m_s, .009);
  EXPECT_DOUBLE_EQ(processParamsForFeature(defaults, hb_perception::ProfileCutFeatureType::Unknown, .012).cut_speed_m_s, .009);
}

TEST(FlangeTail, DefaultsAndForwardReturnKeepCanonicalRetractAndSpeed) {
  CutProcessParams defaults;
  EXPECT_DOUBLE_EQ(defaults.flange_lead_in_m,.008);EXPECT_DOUBLE_EQ(defaults.flange_back_cut_m,.008);
  EXPECT_DOUBLE_EQ(defaults.flange_lead_out_m,.003);EXPECT_DOUBLE_EQ(defaults.flange_retry_extra_inboard_m,.001);
  auto c=cut();const auto original=c.process;auto m=model();
  const auto solve=[](auto& state,const auto& pose){state.setVariablePosition("travel",pose.translation().x());return true;};
  ASSERT_TRUE(addFlangeTail(c,hb_perception::ProfileCutFeatureType::Flange,true,m,"arm","torch",.1,.1,solve));
  ASSERT_TRUE(c.flange_tail);ASSERT_TRUE(c.flange_tail_return);
  EXPECT_EQ(c.process.cut.trajectory_,original.cut.trajectory_);
  EXPECT_EQ(c.process.retract.trajectory_,original.retract.trajectory_);
  const auto& p=c.flange_tail->trajectory_.joint_trajectory.points;
  EXPECT_NEAR(p.front().positions[0],.1,1e-12);EXPECT_NEAR(p.back().positions[0],.103,1e-12);
  for(size_t i=1;i<p.size();++i) {
    const double dt=(rclcpp::Duration(p[i].time_from_start)-rclcpp::Duration(p[i-1].time_from_start)).seconds();
    EXPECT_GT(dt,0);EXPECT_LE((p[i].positions[0]-p[i-1].positions[0])/dt,.008+1e-8);
  }
  moveit::core::RobotState actual(m);actual.setToDefaultValues();
  for(double stopped:{.1,.1012,.103}) {
    actual.setVariablePosition("travel",stopped);actual.update();
    const auto back=flangeTailReturnConnection(c,actual,m,"arm","torch",.1,.1);
    const auto& q=back.trajectory_.joint_trajectory.points;
    EXPECT_DOUBLE_EQ(q.front().positions[0],stopped);EXPECT_NEAR(q.back().positions[0],.1,1e-12);
    for(size_t i=1;i<q.size();++i) EXPECT_LE(q[i].positions[0],q[i-1].positions[0]+1e-12);
  }
  actual.setVariablePosition("travel",.11);actual.update();
  EXPECT_THROW(flangeTailReturnConnection(c,actual,m,"arm","torch",.1,.1),std::runtime_error);
  restoreCanonicalCut(c);EXPECT_FALSE(c.flange_tail);EXPECT_FALSE(c.flange_tail_return);
}
TEST(FlangeTail, ReverseDirectionAndWebInteriorDisabledDoNotExtend) {
  auto m=model();const auto solve=[](auto& s,const auto& p){s.setVariablePosition("travel",p.translation().x());return true;};
  auto c=cut();c.process.cut=path({.1,.06,.01,0});
  EXPECT_FALSE(addFlangeTail(c,hb_perception::ProfileCutFeatureType::Web,true,m,"arm","torch",.1,.1,solve));
  EXPECT_FALSE(addFlangeTail(c,hb_perception::ProfileCutFeatureType::Flange,false,m,"arm","torch",.1,.1,solve));
  c.parameters.flange_lead_out_m=0;
  EXPECT_FALSE(addFlangeTail(c,hb_perception::ProfileCutFeatureType::Flange,true,m,"arm","torch",.1,.1,solve));
  c.parameters.flange_lead_out_m=.003;
  ASSERT_TRUE(addFlangeTail(c,hb_perception::ProfileCutFeatureType::Flange,true,m,"arm","torch",.1,.1,solve));
  EXPECT_NEAR(c.flange_tail->trajectory_.joint_trajectory.points.back().positions[0],-.003,1e-12);
  EXPECT_NEAR(c.flange_tail_return->trajectory_.joint_trajectory.points.back().positions[0],0,1e-12);
}
TEST(FlangeTail, RejectsUnsolvedAndWrongBranchWithoutChangingCut) {
  auto c=cut();const auto saved=c.process.cut.trajectory_;auto m=model();
  EXPECT_THROW(addFlangeTail(c,hb_perception::ProfileCutFeatureType::Flange,true,m,"arm","torch",.1,.1,
      [](auto&,const auto&){return false;}),std::runtime_error);
  EXPECT_THROW(addFlangeTail(c,hb_perception::ProfileCutFeatureType::Flange,true,m,"arm","torch",.1,.1,
      [](auto& s,const auto&){s.setVariablePosition("travel",.5);return true;}),std::runtime_error);
  EXPECT_EQ(c.process.cut.trajectory_,saved);EXPECT_FALSE(c.flange_tail);
}


TEST(FullFlangeRecut, RestoresEightMillimetreEntryInBothDirectionsAndRetainsExit) {
  for(bool reverse:{false,true}) {
    auto c=cut();c.residual_arc_retry=true;c.parameters.flange_lead_in_m=.008;c.parameters.flange_back_cut_m=.008;
    if(reverse) {c.process.approach=path({.11,.1});c.process.cut=path({.1,.06,.01,0});c.process.retract=path({0,-.01});}
    const auto original=c.process;auto m=model();
    ASSERT_TRUE(addCutEntry(c,hb_perception::ProfileCutFeatureType::Flange,m,"arm","torch",.1,.1,std::make_pair(0.,1.)));
    EXPECT_TRUE(c.residual_arc_retry);EXPECT_FALSE(c.flange_retry_used);EXPECT_FALSE(c.residual_retry_exhausted);
    ASSERT_TRUE(c.flange_backtrack);ASSERT_TRUE(c.flange_reentry_forward);ASSERT_TRUE(c.canonical_process);
    EXPECT_NEAR(c.applied_flange_lead_in_m,.008,1e-12);EXPECT_NEAR(c.applied_flange_back_cut_m,.008,1e-12);
    EXPECT_NEAR(c.applied_flange_reentry_m,.009,1e-12);
    const double start=reverse?.1:0.,direction=reverse?-1.:1.,finish=reverse?0.:.1;
    EXPECT_NEAR(c.process.approach.trajectory_.joint_trajectory.points.back().positions[0],start+direction*.008,1e-12);
    EXPECT_NEAR(c.flange_backtrack->trajectory_.joint_trajectory.points.back().positions[0],start,1e-12);
    EXPECT_EQ(c.process.retract.trajectory_,original.retract.trajectory_);
    const auto& retry=c.flange_reentry_forward->trajectory_.joint_trajectory.points;
    EXPECT_NEAR(retry.front().positions[0],start+direction*.009,1e-12);EXPECT_NEAR(retry.back().positions[0],finish,1e-12);
    for(size_t i=1;i<retry.size();++i) EXPECT_GT(direction*(retry[i].positions[0]-retry[i-1].positions[0]),0.);
    // Stops during back-cut or forward traverse both reconnect to the one
    // preapproved retry; after exhaustion they retain the checked saved exit.
    moveit::core::RobotState actual(m);actual.setToDefaultValues();
    for(double stop:{.004,.06}) {
      actual.setVariablePosition("travel",start+direction*stop);actual.update();
      for(bool exit:{false,true}) {
        const auto connection=residualArcConnection(c,actual,m,"arm","torch",.1,.1,exit);
        EXPECT_NEAR(connection.trajectory_.joint_trajectory.points.back().positions[0],exit?finish:start+direction*.009,1e-12);
      }
    }
    const auto prepared=c.process.cut.trajectory_;
    EXPECT_FALSE(addCutEntry(c,hb_perception::ProfileCutFeatureType::Flange,m,"arm","torch",.1,.1,std::make_pair(0.,1.)));
    EXPECT_EQ(c.process.cut.trajectory_,prepared);
    restoreCanonicalCut(c);EXPECT_EQ(c.process.cut.trajectory_,original.cut.trajectory_);
  }
}

TEST(FullFlangeRecut, PartialIntervalsAndWebsKeepForwardOnlyEntry) {
  auto m=model();
  for(const auto type:{hb_perception::ProfileCutFeatureType::Flange,hb_perception::ProfileCutFeatureType::Web}) {
    for(const auto interval:{std::make_pair(0.,.5),std::make_pair(.5,1.),std::make_pair(.2,.8),std::make_pair(.001,1.),std::make_pair(0.,.999),std::make_pair(0.,1.)}) {
      if(type==hb_perception::ProfileCutFeatureType::Flange && interval==std::make_pair(0.,1.)) continue;
      auto c=cut();c.residual_arc_retry=true;c.parameters.flange_lead_in_m=.008;const auto original=c.process;
      ASSERT_TRUE(addCutEntry(c,type,m,"arm","torch",.1,.1,interval));
      EXPECT_EQ(c.process.approach.trajectory_,original.approach.trajectory_);EXPECT_EQ(c.process.cut.trajectory_,original.cut.trajectory_);
      EXPECT_FALSE(c.flange_backtrack);EXPECT_DOUBLE_EQ(c.applied_flange_lead_in_m,0.);EXPECT_NEAR(c.applied_flange_reentry_m,.001,1e-12);
    }
  }
}

TEST(FullFlangeRecut, MissingIntervalDoesNotInferWholeFeatureFromPathLength) {
  auto c=cut();c.residual_arc_retry=true;
  ASSERT_TRUE(addCutEntry(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1));
  EXPECT_FALSE(c.flange_backtrack);EXPECT_DOUBLE_EQ(c.applied_flange_lead_in_m,0.);EXPECT_NEAR(c.applied_flange_reentry_m,.001,1e-12);
}

TEST(FullFlangeRecut, DisabledInboardKeepsGenericRetryAndDisabledBackcutKeepsInboard) {
  auto c=cut();c.residual_arc_retry=true;c.parameters.flange_lead_in_m=0;
  ASSERT_TRUE(addCutEntry(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1,std::make_pair(0.,1.)));
  EXPECT_FALSE(c.flange_backtrack);EXPECT_NEAR(c.applied_flange_reentry_m,.001,1e-12);
  c=cut();c.residual_arc_retry=true;c.parameters.flange_lead_in_m=.008;c.parameters.flange_back_cut_enabled=false;
  ASSERT_TRUE(addCutEntry(c,hb_perception::ProfileCutFeatureType::Flange,model(),"arm","torch",.1,.1,std::make_pair(0.,1.)));
  EXPECT_FALSE(c.flange_backtrack);EXPECT_NEAR(c.applied_flange_lead_in_m,.008,1e-12);
  EXPECT_NEAR(c.applied_flange_reentry_m,.009,1e-12);
}

TEST(FullFlangeRecut, EntryStillAllowsTailAndReturnToCanonicalEndpoint) {
  auto c=cut();c.residual_arc_retry=true;c.parameters.flange_lead_in_m=.008;c.parameters.flange_back_cut_m=.008;auto m=model();
  const auto retract=c.process.retract.trajectory_;
  ASSERT_TRUE(addCutEntry(c,hb_perception::ProfileCutFeatureType::Flange,m,"arm","torch",.1,.1,std::make_pair(0.,1.)));
  ASSERT_TRUE(addFlangeTail(c,hb_perception::ProfileCutFeatureType::Flange,true,m,"arm","torch",.1,.1,
      [](auto& state,const auto& pose){state.setVariablePosition("travel",pose.translation().x());return true;}));
  EXPECT_NEAR(c.flange_tail->trajectory_.joint_trajectory.points.back().positions[0],.103,1e-12);
  EXPECT_NEAR(c.flange_tail_return->trajectory_.joint_trajectory.points.back().positions[0],.1,1e-12);
  EXPECT_EQ(c.process.retract.trajectory_,retract);EXPECT_TRUE(c.residual_arc_retry);
}
