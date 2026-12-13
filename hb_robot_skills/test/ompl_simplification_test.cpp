#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <geometric_shapes/shapes.h>
#include "hb_robot_skills/motion/ompl_simplification.hpp"
#include "hb_robot_skills/motion/guided_transit_bridge.hpp"
#include "hb_robot_skills/motion/checked_joint_path.hpp"
#include "hb_robot_skills/motion/trajectory_splice.hpp"
using namespace hb_robot_skills::motion;
class OmplSimplificationTest:public ::testing::Test {
protected:
  TransitPlannerOptions options;MoveGroup::Plan input;
  void SetUp() override {
    auto u=urdf::parseURDF(R"(<robot name="test"><link name="base"/><link name="slide"/>
      <link name="tip"><collision><geometry><sphere radius="0.025"/></geometry></collision></link>
      <joint name="x" type="prismatic"><parent link="base"/><child link="slide"/><axis xyz="1 0 0"/><limit lower="-2" upper="2" effort="10" velocity="1"/></joint>
      <joint name="y" type="prismatic"><parent link="slide"/><child link="tip"/><axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="10" velocity="1"/></joint></robot>)");
    auto semantic=std::make_shared<srdf::Model>();ASSERT_TRUE(semantic->initString(*u,R"(<robot name="test"><group name="arm"><chain base_link="base" tip_link="tip"/></group></robot>)"));
    auto model=std::make_shared<moveit::core::RobotModel>(u,semantic);
    options.scene=std::make_shared<planning_scene::PlanningScene>(model);options.ompl_simplify_time_s=1;
    auto state=options.scene->getCurrentState();state.setVariablePosition("x",-.4);state.update();
    moveit::core::robotStateToRobotStateMsg(state,input.start_state_);
    input.trajectory_.joint_trajectory.joint_names={"x","y"};
    for(auto q:std::vector<std::vector<double>>{{-.4,0},{-.4,.3},{0,.3},{.4,.3},{.4,0}}) {
      trajectory_msgs::msg::JointTrajectoryPoint p;p.positions=q;
      p.time_from_start=rclcpp::Duration::from_seconds(input.trajectory_.joint_trajectory.points.size());
      input.trajectory_.joint_trajectory.points.push_back(p);
    }
  }
};
TEST_F(OmplSimplificationTest, LowersTravelAndKeepsExactEndpointsAndStrictTime) {
  auto result=simplifyOmplTransit(input,"arm",options,rclcpp::get_logger("test"));
  EXPECT_LT(guidedRouteCost(result),guidedRouteCost(input));
  const auto& p=result.trajectory_.joint_trajectory.points;
  EXPECT_EQ(p.front().positions,input.trajectory_.joint_trajectory.points.front().positions);
  EXPECT_EQ(p.back().positions,input.trajectory_.joint_trajectory.points.back().positions);
  for(size_t i=1;i<p.size();++i) EXPECT_GT(rclcpp::Duration(p[i].time_from_start).nanoseconds(),rclcpp::Duration(p[i-1].time_from_start).nanoseconds());
}

TEST_F(OmplSimplificationTest, SimplifiedStationRouteCannotInheritMovingStartVelocity) {
  input.start_state_.joint_state.velocity={.3,-.2};
  const auto original=input;
  const auto out=simplifyOmplTransit(input,"arm",options,rclcpp::get_logger("test"));
  ASSERT_LT(guidedRouteCost(out),guidedRouteCost(input));
  EXPECT_EQ(out.start_state_.joint_state.velocity,(std::vector<double>{0.,0.}));
  for(const auto* point:{&out.trajectory_.joint_trajectory.points.front(),
                        &out.trajectory_.joint_trajectory.points.back()}) {
    ASSERT_EQ(point->velocities.size(),2u);
    for(double v:point->velocities) EXPECT_NEAR(v,0.,1e-12);
  }
  EXPECT_NO_THROW(reverseStoppedTrajectory(out.trajectory_));
  EXPECT_EQ(input.start_state_,original.start_state_);
  EXPECT_EQ(input.trajectory_,original.trajectory_);
}
TEST_F(OmplSimplificationTest, CannotShortcutThroughObstacleOrIgnoreApplicationRejection) {
  auto scene=options.scene->diff();scene->decoupleParent();
  scene->getWorldNonConst()->addToObject("obstacle",shapes::ShapeConstPtr(new shapes::Box(.2,.2,.2)),Eigen::Isometry3d::Identity());
  options.scene=scene;
  auto result=simplifyOmplTransit(input,"arm",options,rclcpp::get_logger("test"));
  std::string why;EXPECT_TRUE(checkedJointPath(result.trajectory_,scene,"arm",why))<<why;
  options.validate=[](const auto&){return false;};
  result=simplifyOmplTransit(input,"arm",options,rclcpp::get_logger("test"));
  EXPECT_EQ(result.trajectory_,input.trajectory_);
}
TEST_F(OmplSimplificationTest, MissingSceneOrDisabledNeverChangesInput) {
  options.ompl_simplify=false;
  EXPECT_EQ(simplifyOmplTransit(input,"arm",options,rclcpp::get_logger("test")).trajectory_,input.trajectory_);
  options.ompl_simplify=true;options.scene.reset();
  EXPECT_EQ(simplifyOmplTransit(input,"arm",options,rclcpp::get_logger("test")).trajectory_,input.trajectory_);
}
TEST_F(OmplSimplificationTest, DenseHighDetourTakesDirectChordBeforeRandomPasses) {
  auto& points=input.trajectory_.joint_trajectory.points;
  points.clear();
  for(size_t i=0;i<=400;++i) {
    const double u=double(i)/400;
    trajectory_msgs::msg::JointTrajectoryPoint p;
    p.positions={-.4+.8*u,1.2*std::sin(M_PI*u)};
    if(i==400) p.positions[1]=0;
    p.time_from_start=rclcpp::Duration::from_seconds(u*10);
    points.push_back(p);
  }
  options.guide_link="tip";
  auto result=simplifyOmplTransit(input,"arm",options,rclcpp::get_logger("test"));
  EXPECT_NEAR(guidedRouteCost(result),2.4,1e-9);
  for(const auto& p:result.trajectory_.joint_trajectory.points) {
    EXPECT_DOUBLE_EQ(p.positions[1],0);
    EXPECT_GE(p.positions[0],-.4);EXPECT_LE(p.positions[0],.4);
  }
  EXPECT_EQ(result.trajectory_.joint_trajectory.points.front().positions,points.front().positions);
  EXPECT_EQ(result.trajectory_.joint_trajectory.points.back().positions,points.back().positions);
}
TEST_F(OmplSimplificationTest, ZeroBudgetKeepsInputAndCancellationStillPropagates) {
  options.ompl_simplify_time_s=0;
  EXPECT_EQ(simplifyOmplTransit(input,"arm",options,rclcpp::get_logger("test")).trajectory_,input.trajectory_);
  options.ompl_simplify_time_s=1;
  PlanningBudget budget(10,[]{return true;});PlanningBudgetScope scope(budget);
  EXPECT_THROW(simplifyOmplTransit(input,"arm",options,rclcpp::get_logger("test")),PlanningInterrupted);
}
TEST_F(OmplSimplificationTest, WholeAssembledRouteCanRemoveLiftedIntermediateJoin) {
  auto start=options.scene->getCurrentState();
  start.setVariablePositions(input.trajectory_.joint_trajectory.joint_names,
      input.trajectory_.joint_trajectory.points.front().positions);start.update();
  auto goal=start;
  goal.setVariablePositions(input.trajectory_.joint_trajectory.joint_names,
      input.trajectory_.joint_trajectory.points.back().positions);goal.update();
  std::vector<MoveGroup::Plan> legs;
  for(size_t i=1;i<input.trajectory_.joint_trajectory.points.size();++i) {
    MoveGroup::Plan leg=input;
    leg.trajectory_.joint_trajectory.points={input.trajectory_.joint_trajectory.points[i-1],
        input.trajectory_.joint_trajectory.points[i]};
    leg.trajectory_.joint_trajectory.points[0].time_from_start=rclcpp::Duration::from_seconds(0);
    leg.trajectory_.joint_trajectory.points[1].time_from_start=rclcpp::Duration::from_seconds(1);
    legs.push_back(leg);
  }
  std::string error;
  const auto assembled=assembleGuidedTransit(start,goal,"arm",legs,.1,.1,{},error);
  ASSERT_TRUE(assembled)<<error;
  ASSERT_GT(guidedRouteCost(*assembled),2.4);
  const auto result=simplifyOmplTransit(*assembled,"arm",options,rclcpp::get_logger("test"));
  EXPECT_NEAR(guidedRouteCost(result),2.4,1e-9);
  for(const auto& p:result.trajectory_.joint_trajectory.points) EXPECT_DOUBLE_EQ(p.positions[1],0);
  EXPECT_TRUE(checkedJointPath(result.trajectory_,options.scene,"arm",error))<<error;
}
