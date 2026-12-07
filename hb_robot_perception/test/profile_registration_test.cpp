#include <gtest/gtest.h>
#include "hb_robot_perception/observation_registrar.hpp"
#include "hb_robot_perception/profile_multisection.hpp"
#include "hb_robot_perception/profile_library.hpp"
#include <pcl/common/transforms.h>

using namespace hb_perception;

TEST(ProfileRegistration, CentimetreCorrectionIsRetainedAndMeasured) {
    PointCloud reference;
    for (int x=0;x<15;++x) for (int y=0;y<15;++y) {
        PointT p;p.x=x*0.004f;p.y=y*0.004f;p.z=0.1f+0.006f*std::sin(float(x));reference.push_back(p);
    }
    Eigen::Matrix4f transform=Eigen::Matrix4f::Identity();transform(2,3)=0.012f;
    PointCloud observed;pcl::transformPointCloud(reference,observed,transform);
    const auto result=ObservationRegistrar().registerCloud(observed,reference);
    ASSERT_TRUE(result.accepted)<<result.reason;
    EXPECT_NEAR(result.centroid_shift.z(),-0.012,0.001);
    EXPECT_LT(result.after_rms_m,result.before_rms_m);
    EXPECT_GT(result.after_overlap,0.95);
    EXPECT_NEAR(result.fitness_m2,result.after_rms_m*result.after_rms_m,1e-8);
}

TEST(ProfileRegistration, VisibilityPreventsWrongWebFaceFromLookingPerfect) {
    const auto profile=*ProfileLibrary::find("IPN_160");
    SectionModel section;section.camera_origins_2d.emplace_back(0.4f,0);
    for (int i=0;i<60;++i) section.points_2d.emplace_back(0.00315f,-0.03f+i*0.001f);
    ProfileMatcher matcher;
    const auto correct=matcher.evaluate(section,profile,Eigen::Isometry2f::Identity());
    auto wrong=Eigen::Isometry2f::Identity();wrong.translation().x()=0.0063f;
    const auto wrong_face=matcher.evaluate(section,profile,wrong);
    EXPECT_LT(correct.rms_dist,0.00001);
    EXPECT_GT(wrong_face.rms_dist,0.006);
    EXPECT_GT(wrong_face.fit_cost,correct.fit_cost);
}

TEST(ProfileRegistration, SharedFitRetainsAvailableSlicesWithoutFailingAgreement) {
    const auto profile=*ProfileLibrary::find("IPN_160");
    auto cloud=std::make_shared<PointCloud>();
    // Two well-observed faces determine an extrusion axis; other faces are absent.
    const Eigen::Matrix2f rotation=Eigen::Rotation2Df(0.06f).toRotationMatrix();
    const Eigen::Vector2f translation(0.008f,-0.006f);
    for (int zi=-40;zi<=40;++zi) for (int i=0;i<=60;++i) {
        for (const auto& xy: {Eigen::Vector2f(0.00315f,-0.06f+i*0.002f),
                              Eigen::Vector2f(-0.036f+i*0.0012f,0.08f)}) {
            const Eigen::Vector2f p=rotation*xy+translation;
            PointT point;point.x=p.x();point.y=p.y();point.z=zi*0.003f;cloud->push_back(point);
        }
    }
    WorkpieceModel model;model.cloud=cloud;model.l_axes=Eigen::Vector3f::UnitZ();
    model.p_axes.col(0)=Eigen::Vector3f::UnitZ();model.p_axes.col(1)=Eigen::Vector3f::UnitX();model.p_axes.col(2)=Eigen::Vector3f::UnitY();
    MultiSectionConfig config;config.offsets_m={-0.03,0,0.03,0.4};config.target_sections=4;
    const auto fit=fitProfileSections(model,{Eigen::Vector3f(0.4f,0.4f,0)}, {profile},ProfileMatcher(),config);
    ASSERT_TRUE(fit);
    EXPECT_EQ(fit->sections.size(),3u);
    EXPECT_FALSE(fit->agreement_target_met);
    EXPECT_TRUE(fit->used_normal_axis);
    const auto world=ProfileMatcher().makeProfilePose(fit->section,fit->matches.front());
    EXPECT_LT((world.translation().head<2>()-translation).norm(),0.003);
    EXPECT_LT(fit->matches.front().rms_dist,0.003);
    config.coarse_points_per_section=48;config.refine_top_n=5;
    const auto staged=fitProfileSections(model,{Eigen::Vector3f(0.4f,0.4f,0)}, {profile},ProfileMatcher(),config);
    ASSERT_TRUE(staged);
    EXPECT_EQ(staged->sections.size(),fit->sections.size());
    EXPECT_FALSE(staged->agreement_target_met);
    EXPECT_LE(staged->coarse_points,48u*staged->sections.size());
    EXPECT_GT(staged->section.points_2d.size(),staged->coarse_points);
    EXPECT_EQ(staged->section.points_2d.size(),staged->section.normals_2d.size());
    EXPECT_EQ(staged->section.points_2d.size(),staged->section.point_weights.size());
    ASSERT_EQ(staged->candidate_evaluations.size(),1u);
    EXPECT_TRUE(staged->candidate_evaluations.front().refined);
    EXPECT_NEAR(staged->matches.front().rms_dist,fit->matches.front().rms_dist,0.001);
}

TEST(ProfileRegistration, SinglePlaneReportsAxisAmbiguity) {
    auto cloud=std::make_shared<PointCloud>();
    for (int i=0;i<30;++i) for (int j=0;j<30;++j) {
        PointT p;p.x=0.00315f;p.y=i*0.003f;p.z=j*0.003f;cloud->push_back(p);
    }
    AxisDiagnostics diagnostics;
    WorkpieceExtractor().estimateAxisFromNormals(cloud,0.025,&diagnostics);
    EXPECT_FALSE(diagnostics.observable);
    EXPECT_GT(diagnostics.valid_normals,30u);
}
