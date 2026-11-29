#include <gtest/gtest.h>
#include "hb_robot_skills/motion/profile_view_policy.hpp"
#include "hb_robot_skills/motion/profile_visibility.hpp"
using namespace hb_robot_skills::motion;
namespace {
Eigen::Isometry3d camera(double angle) {
    auto pose=Eigen::Isometry3d::Identity();
    pose.translation()=Eigen::Vector3d(0.5*std::cos(angle),0.5*std::sin(angle),0);
    return pose;
}
}
TEST(ProfileViewPolicy, FrontalEnvelopeNeverRecentersOnCurrentView) {
    ProfileInspectionRequest r;
    r.reference_camera_pose=camera(0);
    r.current_camera_pose=camera(0.4);
    r.max_home_distance_m=2.0; // Isolate the fixed-home angular bound.
    EXPECT_TRUE(withinProfileViewEnvelope(r,camera(0.5)));
    EXPECT_FALSE(withinProfileViewEnvelope(r,camera(0.8)));
    EXPECT_FALSE(withinProfileViewEnvelope(r,camera(3.14)));
    r.max_home_distance_m=0.35;
    auto too_far=camera(0);too_far.translation().x()+=0.36;
    EXPECT_FALSE(withinProfileViewEnvelope(r,too_far));
}
TEST(ProfileViewPolicy, RotationInPlaceIsNotGeometricDiversity) {
    ProfileInspectionRequest r;r.visited_camera_poses={camera(0)};
    auto rolled=camera(0);
    rolled.linear()=Eigen::AngleAxisd(1.0,Eigen::Vector3d::UnitX()).toRotationMatrix();
    EXPECT_NEAR(nearestViewSeparation(r,rolled),0,1e-8);
    EXPECT_LT(nearestViewSeparation(r,camera(0.05)),r.min_view_separation_rad);
    EXPECT_GT(nearestViewSeparation(r,camera(0.35)),r.min_view_separation_rad);
}

TEST(ProfileVisibility, EarlierFlangeIntersectionBlocksFacingSurface) {
    SectionEdges edges{{{-1,0},{1,0}},{{1,0},{1,-1}},{{1,-1},{-1,-1}},{{-1,-1},{-1,0}}};
    EXPECT_TRUE(profileRayVisible({0,2},{0,0},edges));
    EXPECT_FALSE(profileRayVisible({0,2},{0,-1},edges));
    EXPECT_FALSE(profileRayVisible({0,2},{1,-.5},edges));
    EXPECT_TRUE(profileRayVisible({2,0},{1,-.5},edges));
}
TEST(ProfileVisibility, BodyFrustumRejectsBehindCameraAndOutsideImage) {
    const auto pose=Eigen::Isometry3d::Identity();
    EXPECT_TRUE(profileInFrustum(pose,{.4,.03,.02},1.4,1.0,.75));
    EXPECT_FALSE(profileInFrustum(pose,{-.4,0,0},1.4,1.0,.75));
    EXPECT_FALSE(profileInFrustum(pose,{.4,.5,0},1.4,1.0,.75));
    EXPECT_FALSE(profileInFrustum(pose,{.4,0,.5},1.4,1.0,.75));
    EXPECT_FALSE(profileInFrustum(pose,{.8,0,0},1.4,1.0,.75));
}
TEST(ProfileViewPolicy, HomeBoundStopsAccumulatedDriftAndWristWrap) {
    const std::vector<double> home(6,0.0),previous(6,0.4),next(6,0.6);
    EXPECT_TRUE(withinJointEnvelope(next,previous,1.0,3.0));
    EXPECT_FALSE(withinJointEnvelope(next,home,1.2,3.0));
    auto wrapped=home;wrapped[5]=6.2831853;
    EXPECT_FALSE(withinJointEnvelope(wrapped,home,1.2,3.0));
    EXPECT_FALSE(withinJointEnvelope(home,{},1.2,3.0));
}
