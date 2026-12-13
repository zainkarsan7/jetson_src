#include <gtest/gtest.h>
#include "hb_robot_skills/inspection_station_view.hpp"
using namespace hb_robot_skills;
namespace {
const Eigen::Vector3d a(-.08,0,0),b(.08,0,0),n(0,0,1),axial(0,1,0);
Eigen::Isometry3d front() {return frontInspectionPose({0,0,.3},n,Eigen::Matrix3d::Identity());}
InspectionViewCheck check(const Eigen::Isometry3d& p, InspectionViewPolicy policy={},double width=640) {
  return checkInspectionView(p,a,b,n,axial,width,480,policy,[](const auto& q){
    return Eigen::Vector2d(600*q.x()/q.z()+320,600*q.y()/q.z()+240);});
}
}
TEST(InspectionStationView, FullFeatureFitsWithMargins) {
  const auto r=check(front());EXPECT_TRUE(r);EXPECT_EQ(r.visible,21u);
  EXPECT_NEAR(r.axis_angle_rad,0,1e-8);EXPECT_NEAR(r.incidence_rad,0,1e-8);
  EXPECT_GT(r.pixel_margin,100);
}
TEST(InspectionStationView, OpticalRollDoesNotChangeFrontalDirection) {
  for(double angle:{-3.14,-2.,-.5,0.,.5,2.,3.14}) {
    auto p=front();p.linear()*=Eigen::AngleAxisd(angle,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const auto r=check(p);EXPECT_TRUE(r);EXPECT_NEAR(r.axis_angle_rad,0,1e-8);
  }
}
TEST(InspectionStationView, RejectsObliqueDirectMidpointDespiteVisibleCentre) {
  const auto p=cutStationLookAt({.2,0,.3},{0,0,0},Eigen::Matrix3d::Identity());
  EXPECT_GT((p.inverse()*Eigen::Vector3d::Zero()).z(),.3);
  EXPECT_EQ(check(p).failed,"optical_axis_not_front_facing");
}
TEST(InspectionStationView, RotatingCameraDoesNotFixGrazingViewpoint) {
  auto p=front();p.translation().x()=.2;
  EXPECT_EQ(check(p).failed,"feature_view_too_oblique");
}
TEST(InspectionStationView, VisibleCentreDoesNotHideTruncatedEndpoints) {
  auto p=front();p.translation().z()=.12;
  const auto r=check(p);EXPECT_EQ(r.failed,"full_feature_outside_image");
  EXPECT_LT(r.visible,r.required);EXPECT_LT(r.pixel_margin,0);
}
TEST(InspectionStationView, ChecksBothEndsAndAxialBand) {
  InspectionViewPolicy p;p.half_band_m=.14;
  EXPECT_EQ(check(front(),p).failed,"full_feature_outside_image");
  EXPECT_EQ(check(front(),{},400).failed,"full_feature_outside_image");
}
TEST(InspectionStationView, DistortionProjectionActuallyControlsAcceptance) {
  const auto r=checkInspectionView(front(),a,b,n,axial,640,480,{},[](const auto&){return Eigen::Vector2d(-1,240);});
  EXPECT_EQ(r.failed,"full_feature_outside_image");EXPECT_EQ(r.visible,0u);
}
TEST(InspectionStationView, AllowsLargePositionRelaxationWithoutRotatingAxis) {
  auto p=front();p.translation().z()+=.12;p.translation().x()=.08;
  EXPECT_TRUE(check(p));
}
TEST(InspectionStationView, BehindSurfaceAndInvalidGeometryRejected) {
  auto p=front();p.translation().z()=-.3;EXPECT_EQ(check(p).failed,"camera_behind_selected_surface");
  InspectionViewPolicy policy;policy.max_angle_rad=std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(check(front(),policy).failed,"invalid_view_geometry");
}
TEST(InspectionStationView, UsesActualOpticalFrameNotHousingAxis) {
  auto housing=front();housing.linear()*=Eigen::AngleAxisd(M_PI/2,Eigen::Vector3d::UnitY()).toRotationMatrix();
  EXPECT_EQ(check(housing).failed,"optical_axis_not_front_facing");
  Eigen::Isometry3d housing_from_optical=Eigen::Isometry3d::Identity();
  housing_from_optical.linear()=Eigen::AngleAxisd(-M_PI/2,Eigen::Vector3d::UnitY()).toRotationMatrix();
  EXPECT_TRUE(check(housing*housing_from_optical));
}
TEST(InspectionStationView, StructuredSearchIsRepeatableBoundedAndRollFree) {
  const auto p=front();const auto samples=inspectionPoseSamples(p,.12,M_PI,48);
  const auto again=inspectionPoseSamples(p,.12,M_PI,48);
  ASSERT_LE(samples.size(),49u);ASSERT_EQ(samples.size(),again.size());
  size_t translated=0;bool reverse_roll=false,backed_away=false;
  for(size_t i=0;i<samples.size();++i) {
    EXPECT_TRUE(samples[i].pose.matrix().isApprox(again[i].pose.matrix()));
    EXPECT_LE((samples[i].pose.translation()-p.translation()).norm(),.120001);
    EXPECT_TRUE(samples[i].pose.linear().col(2).isApprox(p.linear().col(2)));
    translated+=samples[i].position_offset>0;
    reverse_roll|=std::abs(samples[i].roll-M_PI)<1e-9;
    backed_away|=samples[i].pose.translation().z()>.41;
  }
  EXPECT_GT(translated,20u);EXPECT_TRUE(reverse_roll);EXPECT_TRUE(backed_away);
  EXPECT_EQ(inspectionPoseSamples(p,0,0,0).size(),1u);
}
TEST(InspectionStationView, MidpointSeedPreservesRollWhileRemovingObliqueness) {
  const auto seed=cutStationLookAt({.12,0,.3},{0,0,0},Eigen::Matrix3d::Identity());
  const auto p=frontInspectionPose(seed.translation(),n,seed.linear());
  EXPECT_TRUE(p.translation().isApprox(seed.translation()));
  EXPECT_TRUE(p.linear().col(2).isApprox(-n));
  EXPECT_NEAR(p.linear().determinant(),1,1e-10);
}

TEST(InspectionStationView, SavedIncidenceCrossingLimitRetainsFramingAndAxisChecks) {
  auto p=front();p.translation().z()=.5;p.translation().x()=.139;
  EXPECT_EQ(check(p).failed,"feature_view_too_oblique");
  const auto retained=[&](const Eigen::Isometry3d& pose) {
    return checkInspectionView(pose,a,b,n,axial,640,480,{},[](const auto& q){
      return Eigen::Vector2d(600*q.x()/q.z()+320,600*q.y()/q.z()+240);},true);
  };
  auto r=retained(p);EXPECT_TRUE(r);EXPECT_EQ(r.visible,21u);EXPECT_GT(r.incidence_rad,M_PI/12);
  p.translation().x()=.4;EXPECT_EQ(retained(p).failed,"full_feature_outside_image");
  p=front();p.linear()*=Eigen::AngleAxisd(.3,Eigen::Vector3d::UnitX()).toRotationMatrix();
  EXPECT_EQ(retained(p).failed,"optical_axis_not_front_facing");
  p=front();p.translation().z()=-.3;EXPECT_EQ(retained(p).failed,"camera_behind_selected_surface");
  p=front();p.translation().z()=1.4;EXPECT_EQ(retained(p).failed,"feature_outside_depth_range");
}
