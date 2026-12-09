#include <gtest/gtest.h>
#include "hb_robot_perception/profile_clustering.hpp"
#include "hb_robot_perception/profile_library.hpp"

using namespace hb_perception;
namespace {
PointCloud::Ptr patch(float x0,float x1,float y0,float y1) {
    auto cloud=std::make_shared<PointCloud>();
    for (int z=-60;z<=60;++z) for (int i=0;i<=45;++i) {
        PointT p;p.x=x0+(x1-x0)*i/45;p.y=y0+(y1-y0)*i/45;p.z=z*0.006f;
        cloud->push_back(p);
    }
    return cloud;
}
MultiSectionConfig config() {
    MultiSectionConfig c;c.offsets_m={-0.04,0,0.04};c.max_points_per_section=120;
    c.coarse_points_per_section=48;c.refine_top_n=2;return c;
}
}
TEST(ProfileClustering, RadiusUsesEachProfileAndKeepsLegacyFloor) {
    EXPECT_NEAR(profileConnectionRadius(*ProfileLibrary::find("IPN_160"),0.5),0.08814193,0.0000001);
    EXPECT_NEAR(profileConnectionRadius(*ProfileLibrary::find("IPE_600"),0.5),0.319531,0.00001);
    EXPECT_DOUBLE_EQ(profileConnectionRadius(*ProfileLibrary::find("IPN_160"),0),0.04);
    EXPECT_THROW(profileConnectionRadius(*ProfileLibrary::find("IPN_160"),-1),std::invalid_argument);
}
TEST(ProfileClustering, UnionDoesNotChainThroughFixturesAndKeepsPairs) {
    WorkpieceExtractor e;
    std::vector<WorkpieceModel> components;
    for (float y:{1.0f,1.07f,1.14f}) components.push_back(*e.modelFromCloud(patch(-.03,.03,y,y)));
    const auto proposals=profileClusterProposals(components,{*ProfileLibrary::find("IPN_160")},.5);
    ASSERT_EQ(proposals.size(),1u);
    EXPECT_EQ(proposals[0].components,(std::vector<std::size_t>{0,1}));
    const auto larger=profileClusterProposals(components,{*ProfileLibrary::find("IPE_600")},.5);
    EXPECT_EQ(larger.size(),3u); // both pairs plus the union
}
TEST(ProfileClustering, OriginalRemainsWhenAddedSurfaceCannotFitProfile) {
    auto cloud=patch(-.037,.037,.92,.92);
    *cloud+=*patch(-.037,.037,.86,.86); // unrelated parallel plate 60 mm away
    const auto profiles=std::vector<ProfileModel>{*ProfileLibrary::find("IPN_160")};
    ProfileClusteringConfig enabled,disabled;disabled.enabled=false;
    const auto original=fitProfileClusters(cloud,.0025,{},profiles,ProfileMatcher(),config(),disabled);
    const auto compared=fitProfileClusters(cloud,.0025,{},profiles,ProfileMatcher(),config(),enabled);
    ASSERT_TRUE(original);ASSERT_TRUE(compared);
    EXPECT_EQ(compared->selected_components,1u)<<compared->comparison;
    EXPECT_EQ(original->fit.workpiece.cloud->size(),compared->fit.workpiece.cloud->size());
    EXPECT_NEAR(original->fit.matches.front().rms_dist,compared->fit.matches.front().rms_dist,1e-7);
    EXPECT_NE(compared->comparison.find("selected=original"),std::string::npos);
}
TEST(ProfileClustering, OccludedWebCanJoinFlangeWithoutChangingLegacyExtractor) {
    auto cloud=patch(-.037,.037,.92,.92);
    *cloud+=*patch(.00315,.00315,.97,1.03); // hidden 50 mm corner connection
    WorkpieceExtractor extractor;
    const auto original=extractor.extract(cloud,.0025);
    ASSERT_TRUE(original);
    const auto compared=fitProfileClusters(cloud,.0025,{},
        {*ProfileLibrary::find("IPN_160")},ProfileMatcher(),config());
    ASSERT_TRUE(compared);
    EXPECT_EQ(compared->selected_components,2u)<<compared->comparison;
    EXPECT_GT(compared->fit.workpiece.cloud->size(),original->cloud->size());
    EXPECT_LT(compared->fit.matches.front().rms_dist,.004);
    EXPECT_TRUE(compared->fit.used_normal_axis);
}
TEST(ProfileClustering, ImprovedPartialSurfaceDoesNotNeedFinalInspectionSupport) {
    auto cloud=patch(-.037,.037,.92,.92);
    auto web=patch(.00315,.00315,.97,1.03);
    for (std::size_t i=0;i<web->size();i+=4) web->points[i].x+=.012f;
    *cloud+=*web;
    ProfileClusteringConfig policy;policy.minimum_added_support=.99;
    const auto fit=fitProfileClusters(cloud,.0025,{},
        {*ProfileLibrary::find("IPN_160")},ProfileMatcher(),config(),policy);
    ASSERT_TRUE(fit);
    EXPECT_EQ(fit->selected_components,2u)<<fit->comparison;
}
