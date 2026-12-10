#include <gtest/gtest.h>
#include "hb_robot_skills/inspection_laser_route.hpp"
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>

using namespace hb_robot_skills;
namespace {
struct RouteFixture {
  hb_perception::ProfileCutFeature feature;
  LaserLineConfig config;
  moveit::core::RobotModelPtr model;
  std::unique_ptr<moveit::core::RobotState> station;
  planning_scene::PlanningScenePtr scene;
  std_msgs::msg::Header header;
  RouteFixture() {
    feature.name="flange";feature.type=hb_perception::ProfileCutFeatureType::Flange;
    feature.start={0,0};feature.end={.06f,0};feature.outward_normal={0,1};
    config.sensor_frame="sensor";config.station_delta=1.65;config.standoff_search_radius=.01;
    const std::string xml=R"(<robot name="route_test"><link name="base"/><link name="x"/><link name="y"/><link name="sensor"/>
      <joint name="x_joint" type="prismatic"><parent link="base"/><child link="x"/><axis xyz="1 0 0"/>
        <limit lower="-2" upper="2" effort="10" velocity="1"/></joint>
      <joint name="y_joint" type="prismatic"><parent link="x"/><child link="y"/><axis xyz="0 1 0"/>
        <limit lower="-2" upper="2" effort="10" velocity="1"/></joint>
      <joint name="mount" type="fixed"><parent link="y"/><child link="sensor"/>
        <origin xyz="0 0 0" rpy="3.141592653589793 0 -1.570796326794897"/></joint></robot>)";
    auto urdf=urdf::parseURDF(xml);auto srdf=std::make_shared<srdf::Model>();
    srdf->initString(*urdf,R"(<robot name="route_test"><group name="arm"><chain base_link="base" tip_link="sensor"/></group></robot>)");
    model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
    station=std::make_unique<moveit::core::RobotState>(model);station->setToDefaultValues();
    station->setVariablePosition("y_joint",.30);station->update();
    scene=std::make_shared<planning_scene::PlanningScene>(model);scene->setCurrentState(*station);
    header.frame_id="base";
  }
  auto geometry() const {return LaserLineGeometry(feature,Eigen::Isometry3d::Identity());}
  auto route() const {
    auto state=*station;std::vector<LaserPlan> legs;const double home_y=station->getVariablePosition("y_joint");
    for(int leg=0;leg<3;++leg) {
      LaserPlan plan;moveit::core::robotStateToRobotStateMsg(state,plan.start_state_);
      auto& t=plan.trajectory_.joint_trajectory;t.joint_names={"x_joint","y_joint"};
      for(int i=0;i<=30;++i) {
        const double s=i/30.;double x=0,y=home_y,time=s;
        if(leg==0) y=home_y+s*(config.standoff-home_y);
        if(leg==1) {x=s*geometry().length;y=config.standoff;time=s*geometry().length/config.speed;}
        if(leg==2) {x=(1-s)*geometry().length;y=config.standoff+s*(home_y-config.standoff);}
        trajectory_msgs::msg::JointTrajectoryPoint p;p.positions={x,y};p.velocities={0,0};
        p.time_from_start=rclcpp::Duration::from_seconds(time);t.points.push_back(p);
      }
      state.setVariablePositions(t.joint_names,t.points.back().positions);state.update();legs.push_back(plan);
    }
    return LaserSweepPlan{geometry(),std::move(legs),0.,config.standoff};
  }
  auto message() const {return laserRouteMessage(route(),config,Eigen::Isometry3d::Identity(),*station,"arm","context","flange",header);}
  auto reuse(const hb_robot_interfaces::msg::InspectionLaserRoute& msg,std::string& reason) const {
    return reuseLaserRoute(msg,"context","flange","base",geometry(),config,Eigen::Isometry3d::Identity(),*station,"arm",scene,scene,reason);
  }
};
}
TEST(InspectionLaserRoute, ReusesCompleteCheckedRoundTrip) {
  RouteFixture f;std::string why;auto result=f.reuse(f.message(),why);ASSERT_TRUE(result)<<why;
  EXPECT_EQ(result->legs.size(),3u);EXPECT_EQ(why,"retained_pre_cut_route_valid");
}
TEST(InspectionLaserRoute, PermitsCheckedStationaryEntryWithoutInventingMotion) {
  RouteFixture f;f.station->setVariablePosition("y_joint",f.config.standoff);f.station->update();
  auto msg=f.message();msg.legs[0].joint_trajectory.points.resize(1);
  std::string why;EXPECT_TRUE(f.reuse(msg,why))<<why;
}
TEST(InspectionLaserRoute, RejectsChangedContextGeometryMountOrSettings) {
  RouteFixture f;std::string why;auto msg=f.message();msg.context_id="older";EXPECT_FALSE(f.reuse(msg,why));
  msg=f.message();f.config.station_delta=1.6;EXPECT_FALSE(f.reuse(msg,why));
  f.config.station_delta=1.65;f.feature.start.x()+=.001;EXPECT_FALSE(f.reuse(msg,why));
  const auto g=f.geometry();auto mount=Eigen::Isometry3d::Identity();mount.translation().x()=.001;
  EXPECT_NE(laserRouteSignature(g,f.config,mount),laserRouteSignature(g,f.config,Eigen::Isometry3d::Identity()));
}
TEST(InspectionLaserRoute, RejectsWrongStationAndBrokenConnections) {
  RouteFixture f;std::string why;auto msg=f.message();msg.station.position[0]+=.01;EXPECT_FALSE(f.reuse(msg,why));
  msg=f.message();msg.legs[1].joint_trajectory.points.front().positions[0]+=.01;
  EXPECT_FALSE(f.reuse(msg,why));EXPECT_EQ(why,"cached_route_discontinuous");
  msg=f.message();msg.starts[1].joint_state.position[0]+=.01;EXPECT_FALSE(f.reuse(msg,why));
  EXPECT_EQ(why,"cached_start_metadata");
}
TEST(InspectionLaserRoute, RejectsBadTimingAndScanGeometry) {
  RouteFixture f;std::string why;auto msg=f.message();auto& points=msg.legs[1].joint_trajectory.points;
  points[1].time_from_start=points[0].time_from_start;EXPECT_FALSE(f.reuse(msg,why));EXPECT_EQ(why,"cached_timing");
  msg=f.message();msg.legs[1].joint_trajectory.points[12].positions[1]+=.01;
  EXPECT_FALSE(f.reuse(msg,why));EXPECT_EQ(why,"cached_laser_axis_or_standoff");
  msg=f.message();for(auto& p:msg.legs[1].joint_trajectory.points)
    p.time_from_start=rclcpp::Duration(std::chrono::nanoseconds(rclcpp::Duration(p.time_from_start).nanoseconds()/2));
  EXPECT_FALSE(f.reuse(msg,why));EXPECT_EQ(why,"cached_sweep_duration");
}
TEST(InspectionLaserRoute, RelaxedStationAllowanceDoesNotRelaxAdjacentStep) {
  RouteFixture f;EXPECT_NO_THROW(f.config.validate());EXPECT_DOUBLE_EQ(f.config.joint_step,.15);
  std::string why;auto msg=f.message();msg.legs[1].joint_trajectory.points[10].positions[0]+=.16;
  EXPECT_FALSE(f.reuse(msg,why));EXPECT_EQ(why,"cached_adjacent_step");
  f.config.station_delta=2.01;EXPECT_THROW(f.config.validate(),std::invalid_argument);
}
TEST(InspectionLaserRoute, ChecksCurrentCollisionScene) {
  RouteFixture f;std::string why;auto msg=f.message();
  // An attached body changes independently of the cached path and must be checked.
  moveit_msgs::msg::AttachedCollisionObject body;body.link_name="sensor";body.object.header.frame_id="sensor";
  body.object.id="probe";body.object.operation=moveit_msgs::msg::CollisionObject::ADD;
  shape_msgs::msg::SolidPrimitive shape;shape.type=shape_msgs::msg::SolidPrimitive::BOX;shape.dimensions={.02,.02,.02};
  geometry_msgs::msg::Pose pose;pose.orientation.w=1.;body.object.primitives={shape};body.object.primitive_poses={pose};
  ASSERT_TRUE(f.scene->processAttachedCollisionObjectMsg(body));
  moveit_msgs::msg::CollisionObject wall;wall.id="environment";wall.header.frame_id="base";
  wall.operation=moveit_msgs::msg::CollisionObject::ADD;pose.position.y=.22;pose.position.x=.03;
  wall.primitives={shape};wall.primitive_poses={pose};ASSERT_TRUE(f.scene->processCollisionObjectMsg(wall));
  EXPECT_FALSE(f.reuse(msg,why));EXPECT_NE(why.find("collision"),std::string::npos)<<why;
}
