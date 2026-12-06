#include <gtest/gtest.h>
#include "hb_robot_skills/motion/torch_axis_geometry.hpp"
using namespace hb_robot_skills::motion;

TEST(TorchAxisGeometry, NormalTorchUnchangedAndTiltHitsRequestedEdge) {
  Eigen::Isometry3d normal=Eigen::Isometry3d::Identity();normal.translation()=Eigen::Vector3d(.1,.2,.01);
  auto straight=axisAwareTcpPose(normal,.01,normal.linear());
  ASSERT_TRUE(straight);EXPECT_TRUE(straight->matrix().isApprox(normal.matrix()));
  const Eigen::Vector3d surface(.1,.2,0);
  // Direction seen on the failed bottom flange: ~4.13 mm along feature and
  // ~2.74 mm along beam at 10 mm normal clearance.
  const Eigen::Vector3d axis=Eigen::Vector3d(.0041339,.0027407,.01).normalized();
  const Eigen::Matrix3d rotation=Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(),axis).toRotationMatrix();
  auto before=normal;before.linear()=rotation;
  const auto wrong=torchSurfaceIntersection(before,surface,Eigen::Vector3d::UnitZ());
  ASSERT_TRUE(wrong);EXPECT_NEAR(wrong->point.x()-surface.x(),-.0041339,1e-10);
  EXPECT_NEAR(wrong->point.y()-surface.y(),-.0027407,1e-10);
  const auto corrected=axisAwareTcpPose(normal,.01,rotation);ASSERT_TRUE(corrected);
  const auto hit=torchSurfaceIntersection(*corrected,surface,Eigen::Vector3d::UnitZ());ASSERT_TRUE(hit);
  EXPECT_NEAR((hit->point-surface).norm(),0,1e-12);
  EXPECT_NEAR(hit->normal_clearance,.01,1e-12);
  EXPECT_TRUE(corrected->linear().isApprox(rotation));
  const auto equivalent=normalOffsetPoint(*corrected,surface,Eigen::Vector3d::UnitZ());ASSERT_TRUE(equivalent);
  EXPECT_NEAR((*equivalent-normal.translation()).norm(),0,1e-12);
}
TEST(TorchAxisGeometry, ApproachCutRetractAndRigidRelocalizationPreserveSurface) {
  const Eigen::Matrix3d orientation=Eigen::AngleAxisd(.47,Eigen::Vector3d::UnitY()).toRotationMatrix();
  Eigen::Isometry3d correction=Eigen::Isometry3d::Identity();
  correction.linear()=Eigen::AngleAxisd(.12,Eigen::Vector3d(1,2,3).normalized()).toRotationMatrix();
  correction.translation()=Eigen::Vector3d(.012,-.017,.008);
  for(double clearance:{.0,.01,.06}) for(double x:{.0,.017,.071}) {
    Eigen::Isometry3d nominal=Eigen::Isometry3d::Identity();nominal.translation()=Eigen::Vector3d(x,0,clearance);
    const auto tcp=axisAwareTcpPose(nominal,clearance,orientation);ASSERT_TRUE(tcp);
    const auto hit=torchSurfaceIntersection(correction*(*tcp),correction*Eigen::Vector3d(x,0,0),correction.linear().col(2));
    ASSERT_TRUE(hit);EXPECT_NEAR((hit->point-correction*Eigen::Vector3d(x,0,0)).norm(),0,1e-12);
    EXPECT_NEAR(hit->normal_clearance,clearance,1e-12);
  }
}
TEST(TorchAxisGeometry, RejectsParallelReverseAndNonfiniteAxis) {
  auto nominal=Eigen::Isometry3d::Identity();
  for(double angle:{std::acos(-1.)/2,std::acos(-1.)})
    EXPECT_FALSE(axisAwareTcpPose(nominal,.01,Eigen::AngleAxisd(angle,Eigen::Vector3d::UnitY()).toRotationMatrix()));
  EXPECT_FALSE(axisAwareTcpPose(nominal,std::numeric_limits<double>::quiet_NaN(),Eigen::Matrix3d::Identity()));
}
