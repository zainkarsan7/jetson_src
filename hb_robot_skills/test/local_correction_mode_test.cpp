#include <gtest/gtest.h>
#include <limits>
#include "hb_robot_skills/local_cut_registration.hpp"

using namespace hb_robot_skills::local_registration;

TEST(LocalCorrectionMode, ValidatesModesAndLocksAttitudeForBothTranslationModes) {
  EXPECT_EQ(correctionMode(0),CorrectionMode::DepthOnly);
  EXPECT_EQ(correctionMode(1),CorrectionMode::TranslationOnly);
  EXPECT_EQ(correctionMode(2),CorrectionMode::FullPose);
  EXPECT_FALSE(allowsRotation(correctionMode(0)));
  EXPECT_FALSE(allowsRotation(correctionMode(1)));
  EXPECT_TRUE(allowsRotation(correctionMode(2)));
  EXPECT_EQ(correctionDofs(correctionMode(0)),1u);
  EXPECT_EQ(correctionDofs(correctionMode(1)),3u);
  EXPECT_EQ(correctionDofs(correctionMode(2)),6u);
  EXPECT_THROW(correctionMode(-1),std::invalid_argument);
  EXPECT_THROW(correctionMode(3),std::invalid_argument);
  EXPECT_THROW(icpStep(Matrix6::Identity(),Vector6::Zero(),CorrectionMode::DepthOnly),std::invalid_argument);
}

TEST(LocalCorrectionMode, TranslationIsSolvedWithRotationConstrainedNotDiscardedAfterwards) {
  Matrix6 h=Matrix6::Identity();h(0,3)=h(3,0)=0.6;
  Vector6 b=Vector6::Zero();b[0]=-.01;b[3]=-.02;
  const auto translation=icpStep(h,b,CorrectionMode::TranslationOnly);
  const auto rigid=icpStep(h,b,CorrectionMode::FullPose);
  EXPECT_EQ(translation.rank,3u);
  EXPECT_NEAR(translation.delta[0],.01,1e-12);
  EXPECT_TRUE(translation.delta.tail<3>().isZero(0));
  EXPECT_GT((translation.delta.head<3>()-rigid.delta.head<3>()).norm(),.01);
  EXPECT_TRUE((h*rigid.delta+b).isZero(1e-12));
}

TEST(LocalCorrectionMode, IndependentSurfaceNormalsRecoverAllThreeTranslations) {
  Matrix6 h=Matrix6::Zero();Vector6 b=Vector6::Zero();
  const Eigen::Vector3d desired(.012,-.009,.006);
  for(int surface=0;surface<3;++surface) for(int i=-5;i<=5;++i) {
    const Eigen::Vector3d n=Eigen::Vector3d::Unit(surface);
    const Eigen::Vector3d p(.01*i,.03-.005*i,.02+.003*i);
    Vector6 j;j.head<3>()=n;j.tail<3>()=p.cross(n)/.1;
    h+=j*j.transpose();b+=j*(-n.dot(desired));
  }
  const auto result=icpStep(h,b,CorrectionMode::TranslationOnly);
  EXPECT_EQ(result.rank,3u);
  EXPECT_TRUE(result.delta.head<3>().isApprox(desired,1e-12));
  EXPECT_TRUE(result.delta.tail<3>().isZero(0));
}

TEST(LocalCorrectionMode, PlanarPatchRetainsUnobservableTangentialTranslation) {
  const Eigen::Vector3d n=Eigen::Vector3d(1,2,3).normalized();
  Matrix6 h=Matrix6::Zero();Vector6 b=Vector6::Zero();
  for(int i=-5;i<=5;++i) for(int j=-5;j<=5;++j) {
    Vector6 jac;jac.head<3>()=n;
    jac.tail<3>()=Eigen::Vector3d(i*.01,j*.01,0).cross(n)/.1;
    h+=jac*jac.transpose();b+=jac*(-.014);
  }
  const auto result=icpStep(h,b,CorrectionMode::TranslationOnly);
  EXPECT_EQ(result.rank,1u);
  EXPECT_TRUE(result.delta.head<3>().isApprox(.014*n,1e-12));
  EXPECT_TRUE(result.delta.tail<3>().isZero(0));
}

TEST(LocalCorrectionMode, FullPoseStillSolvesTranslationAndRotation) {
  const Vector6 desired=(Vector6()<<.007,-.004,.011,.002,-.001,.003).finished();
  const auto result=icpStep(Matrix6::Identity(),-desired,CorrectionMode::FullPose);
  EXPECT_EQ(result.rank,6u);
  EXPECT_TRUE(result.delta.isApprox(desired,1e-12));
}

TEST(LocalCorrectionMode, InvalidOrMissingTranslationConstraintsAreNotFabricated) {
  const auto empty=icpStep(Matrix6::Zero(),Vector6::Zero(),CorrectionMode::TranslationOnly);
  EXPECT_EQ(empty.rank,0u);EXPECT_TRUE(empty.delta.isZero(0));
  Matrix6 h=Matrix6::Identity();h(0,0)=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(observableTranslationStep(h,Vector6::Zero()),std::invalid_argument);
  EXPECT_THROW(observableTranslationStep(Matrix6::Identity(),Vector6::Zero(),0),std::invalid_argument);
}
