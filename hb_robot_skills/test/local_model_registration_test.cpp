#include <gtest/gtest.h>
#include "hb_robot_skills/local_model_registration.hpp"

using namespace hb_robot_skills::local_registration;
namespace {
std::vector<ModelLine> rectangle() {
  return {{{-.037,.08},{.037,.08}},{{.037,.08},{.037,.07}},
          {{.037,.07},{-.037,.07}},{{-.037,.07},{-.037,.08}}};
}
ModelPatch planeAndSide() {
  ModelPatch p;p.faces={{{0,1,0},true},{{1,0,0},false}};
  for(size_t i=0;i<40;++i) {
    p.samples.push_back({{-.035+.0015*i,.08,.002*(int(i%10)-5)},0});
    p.samples.push_back({{.037,.07+.00025*i,.002*(int(i%10)-5)},1});
  }
  return p;
}
std::vector<ModelMatch> shifted(const ModelPatch& p,const Eigen::Vector3d& t) {
  std::vector<ModelMatch> matches;
  for(size_t i=0;i<p.samples.size();++i) {
    const auto& s=p.samples[i];matches.push_back({s.point,s.point+t,p.faces[s.face].normal,s.face,i});
  }
  return matches;
}
}
TEST(LocalModelRegistration, StrategyIsIndependentOfCorrectionMode) {
  EXPECT_EQ(registrationStrategy("model_surfaces"),RegistrationStrategy::ModelSurfaces);
  EXPECT_EQ(registrationStrategy("reference_projected"),RegistrationStrategy::ReferenceProjected);
  EXPECT_THROW(registrationStrategy("other"),std::invalid_argument);
}
TEST(LocalModelRegistration, SamplesIdealGeometryWithoutAnyReferenceObservation) {
  const auto p=sampleModelPatch(rectangle(),{-.037,.08},{.037,.08},{.2,.3,0},.05,.002,.015);
  ASSERT_FALSE(p.samples.empty());size_t top=0,side=0;
  for(const auto& s:p.samples) {
    EXPECT_LT(std::abs(s.point.z()),.05);EXPECT_DOUBLE_EQ(p.faces[s.face].normal.z(),0);
    if(p.faces[s.face].selected) {++top;EXPECT_DOUBLE_EQ(s.point.y(),.08);}
    else {++side;EXPECT_DOUBLE_EQ(s.point.x(),.037);}
  }
  EXPECT_GT(top,100u);EXPECT_GT(side,12u);
}
TEST(LocalModelRegistration, BacksideAndOccludedFacesAreExcluded) {
  const auto b=rectangle();
  EXPECT_FALSE(modelVisible(b,2,{0,.07},{0,.3},{0,-1}));
  // Even a deliberately supplied front-facing normal cannot see through the top face.
  EXPECT_FALSE(modelVisible(b,2,{0,.07},{0,.3},{0,1}));
  EXPECT_TRUE(modelVisible(b,0,{0,.08},{0,.3},{0,1}));
}
TEST(LocalModelRegistration, InvalidGeometryAndSamplingAreRejected) {
  EXPECT_THROW(sampleModelPatch(rectangle(),{0,0},{0,0},{0,.3,0},.05,.002,.015),std::invalid_argument);
  EXPECT_THROW(sampleModelPatch(rectangle(),{-.037,.08},{.037,.08},{0,.3,0},.05,.0001,.015),std::invalid_argument);
  EXPECT_THROW(sampleModelPatch(rectangle(),{0,0},{.02,0},{0,.3,0},.05,.002,.015),std::invalid_argument);
}
TEST(LocalModelRegistration, SideFaceRecoversLateralOffsetWithoutRotationOrAxialMotion) {
  const auto p=planeAndSide();const Eigen::Vector3d shift(.012,.008,.021);
  const auto eq=modelEquations(p,shifted(p,shift),Eigen::Vector3d::Zero());
  const auto step=icpStep(eq.h,eq.gradient,CorrectionMode::TranslationOnly);
  EXPECT_EQ(step.rank,2u);EXPECT_EQ(eq.side_faces,1u);
  EXPECT_NEAR(step.delta.x(),shift.x(),1e-12);EXPECT_NEAR(step.delta.y(),shift.y(),1e-12);
  EXPECT_DOUBLE_EQ(step.delta.z(),0);EXPECT_TRUE(step.delta.tail<3>().isZero(0));
}
TEST(LocalModelRegistration, CropBoundaryDoesNotBecomeAnEdgeConstraint) {
  auto p=planeAndSide();p.samples.erase(std::remove_if(p.samples.begin(),p.samples.end(),
      [](const auto& s){return s.face!=0;}),p.samples.end());
  auto matches=shifted(p,{.012,.008,0});
  for(auto& m:matches) m.observed.x()=std::clamp(m.observed.x(),-.01,.01);
  const auto eq=modelEquations(p,matches,Eigen::Vector3d::Zero());
  const auto step=icpStep(eq.h,eq.gradient,CorrectionMode::TranslationOnly);
  EXPECT_EQ(step.rank,1u);EXPECT_EQ(eq.side_faces,0u);
  EXPECT_DOUBLE_EQ(step.delta.x(),0);EXPECT_NEAR(step.delta.y(),.008,1e-12);
}
TEST(LocalModelRegistration, RepeatedMatchesToOnePixelCannotAuthorizeASideFace) {
  const auto p=planeAndSide();auto matches=shifted(p,{.012,.008,0});
  for(auto& m:matches) if(m.face==1) m.observed_index=999;
  const auto eq=modelEquations(p,matches,Eigen::Vector3d::Zero());
  EXPECT_EQ(eq.side_faces,0u);EXPECT_FALSE(eq.faces[1].active);
  EXPECT_EQ(icpStep(eq.h,eq.gradient,CorrectionMode::TranslationOnly).rank,1u);
}
TEST(LocalModelRegistration, PhysicalFacesHaveBalancedWeightDespitePixelDensity) {
  auto p=planeAndSide();auto matches=shifted(p,{.001,.001,0});
  const auto first=modelEquations(p,matches,Eigen::Vector3d::Zero());
  const auto original=p.samples;const auto original_matches=matches;
  for(size_t repeat=0;repeat<20;++repeat) for(size_t i=0;i<original.size();++i) if(original[i].face==0) {
    p.samples.push_back(original[i]);matches.push_back(original_matches[i]);
  }
  const auto second=modelEquations(p,matches,Eigen::Vector3d::Zero());
  EXPECT_TRUE((first.h.topLeftCorner<3,3>().isApprox(second.h.topLeftCorner<3,3>(),1e-12)));
}
TEST(LocalModelRegistration, ObservabilityFollowsThePhysicalExtrusionInAnyWorldFrame) {
  auto p=planeAndSide();const Eigen::Matrix3d r=Eigen::AngleAxisd(.73,Eigen::Vector3d(1,2,3).normalized()).toRotationMatrix();
  const Eigen::Vector3d origin(1,-2,.4),local_shift(.012,.008,.02);
  for(auto& s:p.samples) s.point=r*s.point+origin;
  for(auto& f:p.faces) f.normal=r*f.normal;
  const auto eq=modelEquations(p,shifted(p,r*local_shift),origin);
  const auto step=icpStep(eq.h,eq.gradient,CorrectionMode::TranslationOnly);
  EXPECT_EQ(step.rank,2u);
  EXPECT_TRUE(step.delta.head<3>().isApprox(r*Eigen::Vector3d(.012,.008,0),1e-10));
  EXPECT_TRUE(step.delta.tail<3>().isZero(0));
}

TEST(LocalModelRegistration, ObservationCropRetainsAnEdgeShiftedBeyondFifteenPercent) {
  EXPECT_TRUE(modelObservationRegion({.057,.08,0},{-.037,.08},{.037,.08},.05,.05));
  EXPECT_FALSE(modelObservationRegion({.10,.08,0},{-.037,.08},{.037,.08},.05,.05));
  EXPECT_FALSE(modelObservationRegion({0,.08,.11},{-.037,.08},{.037,.08},.05,.05));
}
TEST(LocalModelRegistration, NearlyParallelFacesDoNotClaimLateralObservability) {
  Matrix6 h=Matrix6::Zero();const Eigen::Vector3d n=Eigen::Vector3d(.001,1,0).normalized();
  h.topLeftCorner<3,3>()=Eigen::Vector3d::UnitY()*Eigen::Vector3d::UnitY().transpose()+n*n.transpose();
  EXPECT_LT(translationDirectionSupport(h,Eigen::Vector3d::UnitX()),.001);
  EXPECT_GT(translationDirectionSupport(h,Eigen::Vector3d::UnitY()),.99);
  EXPECT_DOUBLE_EQ(translationDirectionSupport(h,Eigen::Vector3d::UnitZ()),0);
}
