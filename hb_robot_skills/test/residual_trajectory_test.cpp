#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include "hb_robot_skills/motion/residual_trajectory.hpp"
using namespace hb_robot_skills::motion;
namespace {
ResidualPlan path() {
  ResidualPlan p;p.trajectory_.joint_trajectory.joint_names={"travel"};
  // Deliberately nonuniform spacing AND timing; recut must not use index/time.
  for(const auto [q,t]:std::vector<std::pair<double,double>>{{0,0},{.01,.2},{.06,2},{.1,4}}) {
    trajectory_msgs::msg::JointTrajectoryPoint point;point.positions={q};
    point.time_from_start=rclcpp::Duration::from_seconds(t);point.velocities={.1};point.accelerations={.2};
    p.trajectory_.joint_trajectory.points.push_back(point);
  }
  return p;
}
moveit::core::RobotModelPtr model() {
  const auto u=urdf::parseURDF(R"(<robot name="test"><link name="base"/><link name="torch"/>
    <joint name="travel" type="prismatic"><parent link="base"/><child link="torch"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>)");
  auto s=std::make_shared<srdf::Model>();s->initString(*u,R"(<robot name="test"><group name="arm"><chain base_link="base" tip_link="torch"/></group></robot>)");
  return std::make_shared<moveit::core::RobotModel>(u,s);
}
}
TEST(ResidualTrajectory, GeometricBoundaryAndInteriorBranchAreRetained) {
  const auto parts=splitResidualTrajectory(path(),{0,.1,.6,1},.3,.8);
  const auto& cut=parts[1].trajectory_.joint_trajectory.points;
  ASSERT_EQ(cut.size(),3u);EXPECT_NEAR(cut.front().positions[0],.03,1e-12);
  EXPECT_DOUBLE_EQ(cut[1].positions[0],.06);EXPECT_NEAR(cut.back().positions[0],.08,1e-12);
  EXPECT_EQ(parts[0].trajectory_.joint_trajectory.points.back().positions,cut.front().positions);
  EXPECT_EQ(parts[2].trajectory_.joint_trajectory.points.front().positions,cut.back().positions);
  EXPECT_DOUBLE_EQ(parts[0].trajectory_.joint_trajectory.points.front().positions[0],0);
  EXPECT_DOUBLE_EQ(parts[2].trajectory_.joint_trajectory.points.back().positions[0],.1);
  EXPECT_TRUE(cut.front().velocities.empty());EXPECT_TRUE(cut.back().accelerations.empty());
}
TEST(ResidualTrajectory, SubMilliradianConnectorKeepsExactEndpointsAndStoppedTiming) {
  const auto m=model();moveit::core::RobotState a(m);a.setToDefaultValues();a.update();auto b=a;
  b.setVariablePosition("travel",.0003);b.update();
  const auto p=exactShortJointConnector(a,b,"arm","torch",.05,.01);
  const auto& points=p.trajectory_.joint_trajectory.points;
  ASSERT_GE(points.size(),2u);EXPECT_DOUBLE_EQ(points.front().positions[0],0.);
  EXPECT_DOUBLE_EQ(points.back().positions[0],.0003);
  EXPECT_GT(rclcpp::Duration(points.back().time_from_start).seconds(),0.);
  EXPECT_NEAR(points.front().velocities[0],0.,1e-12);EXPECT_NEAR(points.back().velocities[0],0.,1e-12);
  b.setVariablePosition("travel",.02);EXPECT_THROW(exactShortJointConnector(a,b,"arm","torch",.05,.01),std::invalid_argument);
}
TEST(ResidualTrajectory, EndpointAndWholeRecutsDoNotInventConnections) {
  const auto endpoint=splitResidualTrajectory(path(),{0,.1,.6,1},.973684,1);
  EXPECT_EQ(endpoint[2].trajectory_.joint_trajectory.points.size(),1u);
  EXPECT_NEAR(endpoint[1].trajectory_.joint_trajectory.points.front().positions[0],.0973684,1e-12);
  const auto whole=splitResidualTrajectory(path(),{0,.1,.6,1},0,1);
  EXPECT_EQ(whole[0].trajectory_.joint_trajectory.points.size(),1u);
  EXPECT_EQ(whole[2].trajectory_.joint_trajectory.points.size(),1u);
  EXPECT_EQ(whole[1].trajectory_.joint_trajectory.points.size(),4u);
}
TEST(ResidualTrajectory, ReverseDirectionAndNestedOriginalCoordinates) {
  const auto parts=splitResidualTrajectory(path(),{1,.9,.4,0},.2,.7);
  EXPECT_NEAR(parts[1].trajectory_.joint_trajectory.points.front().positions[0],.03,1e-12);
  EXPECT_NEAR(parts[1].trajectory_.joint_trajectory.points.back().positions[0],.08,1e-12);
  const auto nested=splitResidualTrajectory(path(),{.2,.25,.5,.7},.3,.6);
  EXPECT_NEAR(nested[1].trajectory_.joint_trajectory.points.front().positions[0],.02,1e-12);
  EXPECT_THROW(splitResidualTrajectory(path(),{.2,.25,.5,.7},.1,.6),std::invalid_argument);
}
TEST(ResidualTrajectory, RejectsBadGeometryTimesAndLayout) {
  EXPECT_THROW(splitResidualTrajectory(path(),{0,.6,.1,1},.2,.5),std::invalid_argument);
  EXPECT_THROW(splitResidualTrajectory(path(),{0,.1,.6,1},.5,.5),std::invalid_argument);
  auto p=path();p.trajectory_.joint_trajectory.points[1].time_from_start=p.trajectory_.joint_trajectory.points[0].time_from_start;
  EXPECT_THROW(splitResidualTrajectory(p,{0,.1,.6,1},.2,.5),std::invalid_argument);
  p=path();p.trajectory_.joint_trajectory.points[1].positions.clear();
  EXPECT_THROW(splitResidualTrajectory(p,{0,.1,.6,1},.2,.5),std::invalid_argument);
}
TEST(ResidualTrajectory, RetimingStopsBoundariesAndPreservesPositionsAndSpeed) {
  const auto m=model();const auto parts=splitResidualTrajectory(path(),{0,.1,.6,1},.3,.8);
  const auto timed=retimeResidualTrajectory(parts[1],m,"arm","torch",.015,.05,.01);
  const auto& p=timed.trajectory_.joint_trajectory.points;const auto& before=parts[1].trajectory_.joint_trajectory.points;
  ASSERT_EQ(p.size(),before.size());EXPECT_NEAR(p.front().velocities[0],0,1e-12);EXPECT_NEAR(p.back().velocities[0],0,1e-12);
  for(size_t i=0;i<p.size();++i) {
    EXPECT_EQ(p[i].positions,before[i].positions);
    if(i) {
      const double dt=(rclcpp::Duration(p[i].time_from_start)-rclcpp::Duration(p[i-1].time_from_start)).seconds();
      EXPECT_GE(dt,(rclcpp::Duration(before[i].time_from_start)-rclcpp::Duration(before[i-1].time_from_start)).seconds()-1e-8);
      EXPECT_LE(std::abs(p[i].positions[0]-p[i-1].positions[0])/dt,.015+1e-8);
    }
  }
  const auto prefix=retimeResidualTrajectory(parts[0],m,"arm","torch",.01,.05,.01);
  const auto suffix=retimeResidualTrajectory(parts[2],m,"arm","torch",.05,.05,.01);
  const auto joined=joinResidualPlans(joinResidualPlans(prefix,timed),suffix);
  EXPECT_EQ(joined.trajectory_.joint_trajectory.points.front().positions,path().trajectory_.joint_trajectory.points.front().positions);
  EXPECT_EQ(joined.trajectory_.joint_trajectory.points.back().positions,path().trajectory_.joint_trajectory.points.back().positions);
  for(size_t i=1;i<joined.trajectory_.joint_trajectory.points.size();++i)
    EXPECT_GT(rclcpp::Duration(joined.trajectory_.joint_trajectory.points[i].time_from_start).nanoseconds(),
        rclcpp::Duration(joined.trajectory_.joint_trajectory.points[i-1].time_from_start).nanoseconds());
}

TEST(ResidualTrajectory, RetimesStationaryRetainedBoundaryAsHold) {
  // Captured retained preview: identical positions separated by 492681 ns.
  auto p=path();auto& points=p.trajectory_.joint_trajectory.points;
  points.resize(2);points[0].positions={-0.7808424620298473};
  points[1].positions=points[0].positions;
  points[1].time_from_start=rclcpp::Duration(0,492681);
  const auto timed=retimeResidualTrajectory(p,model(),"arm","torch",.015,.05,.01);
  const auto& out=timed.trajectory_.joint_trajectory.points;
  ASSERT_EQ(out.size(),2u);
  EXPECT_EQ(out.front().positions,points.front().positions);
  EXPECT_EQ(out.back().positions,points.back().positions);
  EXPECT_EQ(rclcpp::Duration(out.front().time_from_start).nanoseconds(),0);
  EXPECT_EQ(rclcpp::Duration(out.back().time_from_start).nanoseconds(),492681);
  for(const auto& sample:out) {
    ASSERT_EQ(sample.velocities.size(),1u);ASSERT_EQ(sample.accelerations.size(),1u);
    EXPECT_DOUBLE_EQ(sample.velocities[0],0);EXPECT_DOUBLE_EQ(sample.accelerations[0],0);
  }
}

TEST(ResidualTrajectory, DuplicateSamplesKeepGeometryAndParentTimeBudget) {
  auto p=path();auto& points=p.trajectory_.joint_trajectory.points;points.clear();
  // Duplicates at the beginning, interior and end, including a long dwell.
  for(const auto [q,t]:std::vector<std::pair<double,double>>{
      {0,0},{0,.000492681},{.01,.2},{.01,20},{.06,22},{.1,24},{.1,25}}) {
    trajectory_msgs::msg::JointTrajectoryPoint point;point.positions={q};
    point.time_from_start=rclcpp::Duration::from_seconds(t);points.push_back(point);
  }
  const auto timed=retimeResidualTrajectory(p,model(),"arm","torch",.015,.05,.01);
  const auto& out=timed.trajectory_.joint_trajectory.points;
  ASSERT_EQ(out.size(),4u);
  const std::array<double,4> expected_q{0,.01,.06,.1},minimum_times{0,20,22,25};
  for(size_t i=0;i<out.size();++i) {
    EXPECT_DOUBLE_EQ(out[i].positions[0],expected_q[i]);
    if(!i) continue;
    const double dt=(rclcpp::Duration(out[i].time_from_start)-rclcpp::Duration(out[i-1].time_from_start)).seconds();
    EXPECT_GT(dt,0);EXPECT_GE(dt,minimum_times[i]-minimum_times[i-1]-1e-8);
    EXPECT_LE(std::abs(expected_q[i]-expected_q[i-1])/dt,.015+1e-8);
  }
  EXPECT_DOUBLE_EQ(out.front().velocities[0],0);EXPECT_DOUBLE_EQ(out.back().velocities[0],0);
}

TEST(ResidualTrajectory, StationaryHoldSplicesIntoSavedMotion) {
  auto p=path();auto& points=p.trajectory_.joint_trajectory.points;
  points.resize(2);points[1].positions=points[0].positions;
  points[1].time_from_start=rclcpp::Duration(0,492681);
  const auto hold=retimeResidualTrajectory(p,model(),"arm","torch",.015,.05,.01);
  const auto moving=retimeResidualTrajectory(path(),model(),"arm","torch",.015,.05,.01);
  const auto joined=joinResidualPlans(hold,moving);
  const auto& out=joined.trajectory_.joint_trajectory.points;
  for(size_t i=1;i<out.size();++i)
    EXPECT_GT(rclcpp::Duration(out[i].time_from_start).nanoseconds(),
        rclcpp::Duration(out[i-1].time_from_start).nanoseconds());
  EXPECT_EQ(out.back().positions,moving.trajectory_.joint_trajectory.points.back().positions);
}

TEST(ResidualTrajectory, NearButDistinctPositionsAreNotDiscarded) {
  auto p=path();p.trajectory_.joint_trajectory.points[1].positions[0]=1e-7;
  const auto timed=retimeResidualTrajectory(p,model(),"arm","torch",.015,.05,.01);
  const auto& out=timed.trajectory_.joint_trajectory.points;
  ASSERT_EQ(out.size(),p.trajectory_.joint_trajectory.points.size());
  EXPECT_DOUBLE_EQ(out[1].positions[0],1e-7);
  for(size_t i=1;i<out.size();++i)
    EXPECT_GT(rclcpp::Duration(out[i].time_from_start).nanoseconds(),
        rclcpp::Duration(out[i-1].time_from_start).nanoseconds());
}

TEST(ResidualTrajectory, InvalidInputTimingIsNotHiddenByDuplicateCleanup) {
  auto p=path();auto& points=p.trajectory_.joint_trajectory.points;
  points[1].positions=points[0].positions;
  points[1].time_from_start=points[0].time_from_start;
  EXPECT_THROW(retimeResidualTrajectory(p,model(),"arm","torch",.015,.05,.01),std::invalid_argument);
  points[1].time_from_start=rclcpp::Duration(0,492681);
  points[1].positions[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(retimeResidualTrajectory(p,model(),"arm","torch",.015,.05,.01),std::invalid_argument);
}

TEST(ResidualTrajectory, HomeTransitDiscardsSlowParentTimingButKeepsJointPathAndLimits) {
  auto slow=path();
  for(auto& p:slow.trajectory_.joint_trajectory.points)
    p.time_from_start=rclcpp::Duration::from_seconds(rclcpp::Duration(p.time_from_start).seconds()*100);
  const auto transit=retimeTransitTrajectory(slow,model(),"arm","torch",.05,.01);
  const auto process=retimeResidualTrajectory(slow,model(),"arm","torch",.01,.05,.01);
  const auto& points=transit.trajectory_.joint_trajectory.points;
  ASSERT_EQ(points.size(),slow.trajectory_.joint_trajectory.points.size());
  EXPECT_LT(rclcpp::Duration(points.back().time_from_start).seconds(),
      rclcpp::Duration(slow.trajectory_.joint_trajectory.points.back().time_from_start).seconds()/5);
  EXPECT_GE(rclcpp::Duration(process.trajectory_.joint_trajectory.points.back().time_from_start).seconds(),
      rclcpp::Duration(slow.trajectory_.joint_trajectory.points.back().time_from_start).seconds()-1e-8);
  for(size_t i=0;i<points.size();++i) {
    EXPECT_EQ(points[i].positions,slow.trajectory_.joint_trajectory.points[i].positions);
    for(double v:points[i].velocities) EXPECT_LE(std::abs(v),.05+1e-8);
    if(i) EXPECT_GT(rclcpp::Duration(points[i].time_from_start).nanoseconds(),
        rclcpp::Duration(points[i-1].time_from_start).nanoseconds());
  }
  EXPECT_DOUBLE_EQ(points.front().velocities[0],0);EXPECT_DOUBLE_EQ(points.back().velocities[0],0);
}

TEST(ResidualTrajectory, MovingReferenceCannotContaminateStoppedResidualOrHomeRoute) {
  auto parent=path();const auto robot=model();
  moveit::core::RobotState moving(robot);moving.setToDefaultValues();
  moving.setVariableVelocities(std::vector<double>{.6});
  moving.setVariableAccelerations(std::vector<double>{.8});
  moveit::core::robotStateToRobotStateMsg(moving,parent.start_state_);
  for(auto policy:{RetainedTimingPolicy::PreserveProcessTiming,RetainedTimingPolicy::TransitJointLimits}) {
    const auto out=retimeResidualTrajectory(parent,robot,"arm","torch",.015,.05,.01,policy);
    EXPECT_EQ(out.start_state_.joint_state.velocity,(std::vector<double>{0.}));
    const auto& points=out.trajectory_.joint_trajectory.points;
    ASSERT_EQ(points.size(),parent.trajectory_.joint_trajectory.points.size());
    EXPECT_DOUBLE_EQ(points.front().velocities.at(0),0.);
    EXPECT_DOUBLE_EQ(points.back().velocities.at(0),0.);
    EXPECT_NO_THROW(reverseStoppedTrajectory(out.trajectory_));
    for(size_t i=0;i<points.size();++i) {
      EXPECT_EQ(points[i].positions,parent.trajectory_.joint_trajectory.points[i].positions);
      if(i) EXPECT_GT(rclcpp::Duration(points[i].time_from_start).nanoseconds(),
          rclcpp::Duration(points[i-1].time_from_start).nanoseconds());
    }
  }
  EXPECT_EQ(parent.start_state_.joint_state.velocity,(std::vector<double>{.6}));
}
