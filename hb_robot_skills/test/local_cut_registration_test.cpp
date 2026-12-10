#include <gtest/gtest.h>
#include "hb_robot_skills/local_cut_registration.hpp"
#include "hb_robot_skills/local_cut_capture.hpp"
#include "hb_robot_skills/local_cut_scene.hpp"
#include "hb_robot_skills/motion/trajectory_splice.hpp"
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <geometric_shapes/shapes.h>

using namespace hb_robot_skills;
using namespace hb_robot_skills::local_registration;

TEST(LocalStation, DetourLimitRejectsLoopsWithoutPenalizingDirectUnwrappedTravel) {
  moveit_msgs::msg::RobotTrajectory path;path.joint_trajectory.joint_names={"wrist"};
  const auto add=[&](double q){trajectory_msgs::msg::JointTrajectoryPoint p;p.positions={q};path.joint_trajectory.points.push_back(p);};
  add(6.0);add(6.2);add(6.4);
  EXPECT_NEAR(motion::maximumExcessJointTravel(path),0.0,1e-12);
  add(12.0);add(0.0);add(6.4);
  EXPECT_GT(motion::maximumExcessJointTravel(path),20.0);
  path.joint_trajectory.points.back().positions.clear();
  EXPECT_FALSE(std::isfinite(motion::maximumExcessJointTravel(path)));
}

TEST(LocalStation, EstablishedEndpointsDoNotNeedIntersectingRadiusBalls) {
  const std::vector<double> entry{6.0,-1.0},exit{8.4,-.6};
  EXPECT_DOUBLE_EQ(cutStationBranchDistance(entry,entry,exit),0.0);
  EXPECT_DOUBLE_EQ(cutStationBranchDistance(exit,entry,exit),0.0);
  EXPECT_DOUBLE_EQ(cutStationBranchDistance({7.2,-.8},entry,exit),0.0);
  EXPECT_NEAR(cutStationBranchDistance({5.8,-.8},entry,exit),.2,1e-12);
  EXPECT_GT(cutStationBranchDistance({6.0-2*M_PI,-1},entry,exit),6.0);
  EXPECT_THROW(cutStationBranchDistance({1},entry,exit),std::invalid_argument);
}

TEST(LocalStation, ReverseCheckedRoutePreservesGeometryAndTimeDerivatives) {
  moveit_msgs::msg::RobotTrajectory path;path.joint_trajectory.joint_names={"j"};
  trajectory_msgs::msg::JointTrajectoryPoint p;
  p.positions={0};p.velocities={0};p.accelerations={.2};p.time_from_start.sec=0;
  path.joint_trajectory.points.push_back(p);
  p.positions={.4};p.velocities={.3};p.accelerations={.1};p.time_from_start.sec=1;
  path.joint_trajectory.points.push_back(p);
  p.positions={1};p.velocities={0};p.accelerations={-.2};p.time_from_start.sec=3;
  path.joint_trajectory.points.push_back(p);
  const auto reversed=motion::reverseStoppedTrajectory(path);
  const auto& points=reversed.joint_trajectory.points;
  ASSERT_EQ(points.size(),3u);EXPECT_DOUBLE_EQ(points.front().positions[0],1);
  EXPECT_EQ(points.front().time_from_start.sec,0);EXPECT_EQ(points[1].time_from_start.sec,2);
  EXPECT_EQ(points.back().time_from_start.sec,3);EXPECT_DOUBLE_EQ(points[1].velocities[0],-.3);
  EXPECT_DOUBLE_EQ(points[1].accelerations[0],.1);
  EXPECT_EQ(motion::reverseStoppedTrajectory(reversed).joint_trajectory.points,path.joint_trajectory.points);
  path.joint_trajectory.points.back().velocities={.2};
  EXPECT_THROW(motion::reverseStoppedTrajectory(path),std::runtime_error);
  path.joint_trajectory.points.back().velocities={0};path.joint_trajectory.points[1].time_from_start.sec=0;
  EXPECT_THROW(motion::reverseStoppedTrajectory(path),std::runtime_error);
}

TEST(LocalStation, MidpointPreservesTheSolvedUnwrappedJointBranch) {
  const auto samples=cutStationJointSamples({6.0,-1.0},{6.2,-.6});
  ASSERT_EQ(samples.size(),5u);EXPECT_EQ(samples.front().name,"midpoint");
  EXPECT_NEAR(samples.front().positions[0],6.1,1e-12);
  EXPECT_NEAR(samples.front().positions[1],-.8,1e-12);
  EXPECT_EQ(samples[1].positions,(std::vector<double>{6.,-1.}));
  EXPECT_EQ(samples[2].positions,(std::vector<double>{6.2,-.6}));
  EXPECT_THROW(cutStationJointSamples({1.},{1.,2.}),std::invalid_argument);
}

TEST(LocalStation, ObliqueViewKeepsOpticalAxisOnFeatureAndPreservesRoll) {
  const Eigen::Vector3d camera(.12,.3,.04),target(0,0,0);
  const Eigen::Matrix3d roll=Eigen::AngleAxisd(.7,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto pose=cutStationLookAt(camera,target,roll);
  const Eigen::Vector3d image=pose.inverse()*target;
  EXPECT_NEAR(image.x(),0,1e-12);EXPECT_NEAR(image.y(),0,1e-12);EXPECT_GT(image.z(),0);
  EXPECT_NEAR(pose.linear().determinant(),1,1e-12);
  EXPECT_GT(pose.linear().col(1).dot(roll.col(1)),0);
  const auto singular=cutStationLookAt({0,1,0},{0,0,0},Eigen::Matrix3d::Identity());
  EXPECT_TRUE(singular.matrix().allFinite());EXPECT_NEAR(singular.linear().determinant(),1,1e-12);
}

TEST(LocalDepth, RobustOffsetPreservesSurfaceSignWithBackgroundOutliers) {
  std::vector<double> samples(120,.012);samples.insert(samples.end(),30,.045);
  const auto fit=fitDepthOffset(samples,.004);
  EXPECT_NEAR(fit.offset,.012,1e-12);EXPECT_NEAR(fit.rms,0,1e-12);
  EXPECT_EQ(fit.inliers,120u);EXPECT_NEAR(fit.inlier_fraction,.8,1e-12);
  std::fill(samples.begin(),samples.end(),-.009);
  EXPECT_NEAR(fitDepthOffset(samples,.004).offset,-.009,1e-12);
}
TEST(LocalDepth, TiltIsResidualNotAnInventedRotation) {
  std::vector<double> samples;
  for(int i=-50;i<=50;++i) samples.push_back(.01+i*.00015);
  const auto fit=fitDepthOffset(samples,.004);
  EXPECT_NEAR(fit.offset,.01,1e-12);EXPECT_GT(fit.rms,.004);
  EXPECT_THROW(fitDepthOffset({},.004),std::invalid_argument);
}
TEST(LocalStation, ReusedLegSpliceKeepsAllPointsAndStrictTimes) {
  moveit_msgs::msg::RobotTrajectory a,b;a.joint_trajectory.joint_names={"j"};b.joint_trajectory.joint_names={"j"};
  trajectory_msgs::msg::JointTrajectoryPoint p;p.positions={0};p.velocities={0};
  a.joint_trajectory.points.push_back(p);p.positions={1};p.time_from_start.sec=2;a.joint_trajectory.points.push_back(p);
  p.time_from_start.sec=0;b.joint_trajectory.points.push_back(p);p.positions={2};p.time_from_start.sec=3;b.joint_trajectory.points.push_back(p);
  const auto joined=motion::spliceStoppedTrajectories(a,b);
  ASSERT_EQ(joined.joint_trajectory.points.size(),3u);
  EXPECT_EQ(joined.joint_trajectory.points.back().time_from_start.sec,5);
  b.joint_trajectory.points.front().positions={1.1};
  EXPECT_THROW(motion::spliceStoppedTrajectories(a,b),std::runtime_error);
  b.joint_trajectory.points.front().positions={1};b.joint_trajectory.points.front().velocities={.1};
  EXPECT_THROW(motion::spliceStoppedTrajectories(a,b),std::runtime_error);
}

TEST(LocalCapture, OneFeaturePatchDoesNotRequireOtherFlangesOrWebs) {
  LocalFeaturePatch top({-.041,.090},{.041,.090},.05);
  EXPECT_TRUE(top.contains({0,.093,.02},.015));
  EXPECT_FALSE(top.contains({0,-.090,.02},.015)); // Other flange.
  EXPECT_FALSE(top.contains({.00345,0,.02},.015)); // Web.
  EXPECT_FALSE(top.contains({0,.090,.06},.015)); // Outside axial slice.
  const auto projected=top.project({.01,.096,.02});
  EXPECT_NEAR(projected.y(),.090,1e-12);EXPECT_NEAR(projected.z(),.02,1e-12);
}

TEST(LocalCapture, HoistedTransformPreservesPriorCropCoordinates) {
  const Eigen::Isometry3d nominal=Eigen::Translation3d(.2,1.,.1)*Eigen::AngleAxisd(.4,Eigen::Vector3d::UnitX());
  const Eigen::Isometry3d correction=Eigen::Translation3d(.01,-.005,.002)*Eigen::AngleAxisd(.02,Eigen::Vector3d::UnitY());
  const Eigen::Isometry3d camera=Eigen::Translation3d(.3,.9,.3)*Eigen::AngleAxisd(.6,Eigen::Vector3d::UnitZ());
  const Eigen::Vector3d point(.03,-.05,.3);
  const Eigen::Vector3d before=nominal.inverse()*(correction.inverse()*(camera*point));
  const Eigen::Isometry3d local_from_camera=(correction*nominal).inverse()*camera;
  EXPECT_TRUE(before.isApprox(local_from_camera*point,1e-12));
}

TEST(LocalCapture, PartialBatchStillRequiresIndependentFrameAndPointMinima) {
  LocalCaptureCoverage enough{4,8,3,272,180,100};
  EXPECT_TRUE(enough.failedGates().empty());
  auto too_few=enough;too_few.frames=2;
  EXPECT_EQ(too_few.failedGates(),"fresh_frames");
  auto sparse_reference=enough;sparse_reference.reference_points=99;
  EXPECT_EQ(sparse_reference.failedGates(),"reference_feature_points");
  auto sparse_observation=enough;sparse_observation.observed_points=99;
  EXPECT_EQ(sparse_observation.failedGates(),"observed_feature_points");
  sparse_observation.frames=0;sparse_observation.reference_points=0;
  EXPECT_EQ(sparse_observation.failedGates(),"fresh_frames,reference_feature_points,observed_feature_points");
  EXPECT_NE(enough.detail().find("reference_voxels=272"),std::string::npos);
  EXPECT_NE(enough.detail().find("observed_voxels=180"),std::string::npos);
}

TEST(LocalCutRegistration, PlatformRotationHasInverseSignAndUsesPhysicalMountAxes) {
  const Eigen::Quaterniond home=Eigen::Quaterniond::Identity();
  const Eigen::Quaterniond tilted(Eigen::AngleAxisd(0.03,Eigen::Vector3d::UnitX()));
  const Eigen::Matrix3d mount=Eigen::AngleAxisd(1.5707963267948966,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  EXPECT_TRUE(attitudePrior(home,tilted,Eigen::Matrix3d::Identity()).isApprox(tilted.toRotationMatrix().transpose(),1e-12));
  const Eigen::Matrix3d expected=Eigen::AngleAxisd(-0.03,Eigen::Vector3d::UnitY()).toRotationMatrix();
  EXPECT_TRUE(attitudePrior(home,tilted,mount).isApprox(expected,1e-12));
}

TEST(LocalCutRegistration, ArbitraryGyroYawIsNotTreatedAsMeasuredHeading) {
  const Eigen::Quaterniond tilted(Eigen::AngleAxisd(1.0,Eigen::Vector3d::UnitZ())*
      Eigen::AngleAxisd(0.02,Eigen::Vector3d::UnitY()));
  EXPECT_TRUE(rollPitch(tilted).isApprox(Eigen::AngleAxisd(0.02,Eigen::Vector3d::UnitY()).toRotationMatrix(),1e-12));
}

TEST(LocalCutRegistration, PlaneUpdatesDepthAndTiltButNotUnobservableDirections) {
  Matrix6 h=Matrix6::Zero();Vector6 b=Vector6::Zero();
  for(int i=-5;i<=5;++i) for(int j=-5;j<=5;++j) {
    const Eigen::Vector3d point(i*.01,j*.01,0),normal=Eigen::Vector3d::UnitZ();
    Vector6 jac;jac.head<3>()=normal;jac.tail<3>()=point.cross(normal)/.1;
    h+=jac*jac.transpose();b+=jac*.005;
  }
  const auto fit=observableStep(h,b);
  EXPECT_EQ(fit.rank,3u);
  EXPECT_NEAR(fit.delta[2],-.005,1e-12);
  EXPECT_NEAR(fit.delta[0],0,1e-12);EXPECT_NEAR(fit.delta[1],0,1e-12);EXPECT_NEAR(fit.delta[5],0,1e-12);
}

TEST(LocalCutRegistration, FullRankCanCorrectLateralTranslation) {
  const Vector6 desired=(Vector6()<<.007,-.004,.011,.002,-.001,.003).finished();
  const auto fit=observableStep(Matrix6::Identity(),-desired);
  EXPECT_EQ(fit.rank,6u);EXPECT_TRUE(fit.delta.isApprox(desired));
}

TEST(LocalCutScene, CorrectionNeverMutatesParentOrItsRevisionIdentity) {
  auto urdf=urdf::parseURDF("<robot name='fixture'><link name='world'/></robot>");
  auto semantic=std::make_shared<srdf::Model>();ASSERT_TRUE(semantic->initString(*urdf,"<robot name='fixture'/>"));
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,semantic);
  auto parent=std::make_shared<planning_scene::PlanningScene>(model);
  const Eigen::Isometry3d initial=Eigen::Translation3d(1,2,3)*Eigen::Isometry3d::Identity();
  parent->getWorldNonConst()->addToObject("wk_workpiece_collision",shapes::ShapeConstPtr(new shapes::Box(.1,.1,.1)),initial);
  CutLocalContext c;c.header.frame_id="world";c.context_id="local";c.feature_id="web";c.localized=true;
  c.correction.rotation.w=1;c.correction.translation.x=.01;
  const auto copy=localCutScene(parent,c);
  // MoveIt separates object pose from shape-local pose. Check the world shape
  // transform used by collision detection, not the unchanged local shape pose.
  const auto original=parent->getWorld()->getObject("wk_workpiece_collision");
  const auto adjusted=copy->getWorld()->getObject("wk_workpiece_collision");
  ASSERT_EQ(original->global_shape_poses_.size(),1u);ASSERT_EQ(adjusted->global_shape_poses_.size(),1u);
  EXPECT_NEAR(original->global_shape_poses_[0].translation().x(),1,1e-12);
  EXPECT_NEAR(adjusted->global_shape_poses_[0].translation().x(),1.01,1e-12);
  const auto another=localCutScene(parent,c);
  EXPECT_TRUE(another->getWorld()->getObject("wk_workpiece_collision")->global_shape_poses_[0].matrix().isApprox(
      adjusted->global_shape_poses_[0].matrix(),1e-12));
  c.correction.rotation.w=0;EXPECT_THROW(localCutScene(parent,c),std::invalid_argument);
}

TEST(LocalCutScene, ReferenceAndEnvironmentChangesInvalidateContext) {
  CutLocalContext c;c.baseline.scene_id="ref";c.baseline.cut_environment_id="env";
  auto state=c.baseline;EXPECT_TRUE(localBaselineMatches(c,state));
  state.scene_id="new";EXPECT_FALSE(localBaselineMatches(c,state));
  state=c.baseline;state.cut_environment_id="new";EXPECT_FALSE(localBaselineMatches(c,state));
  state=c.baseline;++state.scene_version;EXPECT_FALSE(localBaselineMatches(c,state));
}

TEST(LocalCutScene, NominalFallbackRequiresExplicitFlagAndIdentityTransform) {
  CutLocalContext c;EXPECT_FALSE(cutContextReady(c));
  c.nominal_fallback_approved=true;EXPECT_TRUE(cutContextReady(c));EXPECT_FALSE(c.localized);
  auto u=urdf::parseURDF("<robot name='fixture'><link name='world'/></robot>");
  auto semantic=std::make_shared<srdf::Model>();ASSERT_TRUE(semantic->initString(*u,"<robot name='fixture'/>"));
  auto model=std::make_shared<moveit::core::RobotModel>(u,semantic);
  auto parent=std::make_shared<planning_scene::PlanningScene>(model);
  parent->getWorldNonConst()->addToObject("wk_workpiece_collision",shapes::ShapeConstPtr(new shapes::Box(.1,.1,.1)),Eigen::Isometry3d::Identity());
  c.header.frame_id="world";c.context_id="station";c.feature_id="web";c.correction.rotation.w=1;
  const auto copy=localCutScene(parent,c);
  EXPECT_TRUE(copy->getWorld()->getObject("wk_workpiece_collision")->global_shape_poses_[0].matrix().isApprox(Eigen::Matrix4d::Identity()));
  c.correction.translation.x=.001;EXPECT_THROW(localCutScene(parent,c),std::invalid_argument);
  c.correction.translation.x=0;c.localized=true;EXPECT_THROW(localCutScene(parent,c),std::invalid_argument);
}
