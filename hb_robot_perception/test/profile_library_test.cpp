#include <gtest/gtest.h>
#include <set>
#include "hb_robot_perception/profile_library.hpp"
#include "hb_robot_perception/profile_matcher.hpp"

using hb_perception::ProfileLibrary;

TEST(ProfileLibrary, CatalogHasClosedClockwiseBoundariesAndOutwardFeatures) {
    const auto profiles = ProfileLibrary::flangedProfiles();
    ASSERT_EQ(profiles.size(), 31u);
    std::set<std::string> names;
    for (const auto& p : profiles) {
        SCOPED_TRACE(p.name);
        EXPECT_TRUE(names.insert(p.name).second);
        ASSERT_EQ(p.boundary.size(), 12u);
        ASSERT_EQ(p.cut_features.size(), 4u);
        float area2=0;
        Eigen::Vector2f low=Eigen::Vector2f::Constant(1), high=-low;
        for (std::size_t i=0; i<p.boundary.size(); ++i) {
            const auto& line=std::get<hb_perception::LineSegment2D>(p.boundary[i]);
            const auto& next=std::get<hb_perception::LineSegment2D>(p.boundary[(i+1)%p.boundary.size()]);
            EXPECT_TRUE(line.a.allFinite());
            EXPECT_GT((line.b-line.a).norm(), 0);
            EXPECT_LT((line.b-next.a).norm(), 1e-7);
            low=low.cwiseMin(line.a); high=high.cwiseMax(line.a);
            area2+=line.a.x()*line.b.y()-line.b.x()*line.a.y();
        }
        EXPECT_LT(area2, 0);
        EXPECT_NEAR(high.x()-low.x(), p.width, 1e-7);
        EXPECT_NEAR(high.y()-low.y(), p.height, 1e-7);
        for (const auto& f:p.cut_features) {
            EXPECT_NEAR(f.outward_normal.norm(), 1, 1e-7);
            EXPECT_NEAR((f.end-f.start).dot(f.outward_normal), 0, 1e-7);
            EXPECT_GT((f.start+f.end).dot(f.outward_normal), 0);
        }
    }
}

TEST(ProfileLibrary, PreservesLegacyIPNAndUsesActualHEAHeight) {
    const auto old=ProfileLibrary::makeIPN("IPN_160",.160f,.074f,.0063f,.0095f);
    const auto now=ProfileLibrary::find("IPN_160").value();
    for (std::size_t i=0; i<old.boundary.size(); ++i) {
        const auto& a=std::get<hb_perception::LineSegment2D>(old.boundary[i]);
        const auto& b=std::get<hb_perception::LineSegment2D>(now.boundary[i]);
        EXPECT_LT((a.a-b.a).norm(),1e-7); EXPECT_LT((a.b-b.b).norm(),1e-7);
    }
    EXPECT_EQ(ProfileLibrary::ipnProfiles().size(),3u);
    EXPECT_NEAR(ProfileLibrary::find("HEA_200")->height,.190,1e-7);
    EXPECT_NEAR(ProfileLibrary::find("HEB_200")->height,.200,1e-7);
    for (const auto& p:ProfileLibrary::select({"IPE","HEA","HEB","WF"})) {
        const auto& inner=std::get<hb_perception::LineSegment2D>(p.boundary[2]);
        EXPECT_NEAR(inner.a.y(),inner.b.y(),1e-7);
    }
}

TEST(ProfileLibrary, SelectionHonorsFamiliesExactNamesAndKnownSize) {
    EXPECT_EQ(ProfileLibrary::select({"IPE","HEA"}).size(),15u);
    const auto chosen=ProfileLibrary::select({"IPE","IPN","IPE"},{"IPN_160","IPE_200","IPE_200"});
    ASSERT_EQ(chosen.size(),2u);
    EXPECT_EQ(chosen[0].name,"IPN_160"); EXPECT_EQ(chosen[1].name,"IPE_200");
    const auto pinned=ProfileLibrary::select({"IPN","IPE"},{},"IPE_160");
    ASSERT_EQ(pinned.size(),1u); EXPECT_EQ(pinned[0].name,"IPE_160");
    EXPECT_FALSE(ProfileLibrary::find("IPE_999"));
    const auto measured=ProfileLibrary::select({"WF"},{},"WF_325x300x15");
    ASSERT_EQ(measured.size(),1u);
    EXPECT_NEAR(measured[0].width,.300,1e-7);
    EXPECT_NEAR(measured[0].height,.325,1e-7);
    const auto& web=std::get<hb_perception::LineSegment2D>(measured[0].boundary[3]);
    EXPECT_NEAR(web.a.x(),.0075,1e-7);
    EXPECT_NEAR(web.a.y(),.1475,1e-7);
    EXPECT_NEAR(web.b.y(),-.1475,1e-7);
    const auto larger=ProfileLibrary::select({"WF"},{},"WF_405x360x15");
    ASSERT_EQ(larger.size(),1u);
    EXPECT_NEAR(larger[0].width,.360,1e-7);
    EXPECT_NEAR(larger[0].height,.405,1e-7);
    const auto& larger_web=std::get<hb_perception::LineSegment2D>(larger[0].boundary[3]);
    EXPECT_NEAR(larger_web.a.x(),.0075,1e-7);
    EXPECT_NEAR(larger_web.a.y(),.1875,1e-7);
    EXPECT_NEAR(larger_web.b.y(),-.1875,1e-7);
}

TEST(ProfileLibrary, InvalidSelectionsDoNotSilentlyBroadenMatching) {
    EXPECT_THROW(ProfileLibrary::select({}),std::invalid_argument);
    EXPECT_THROW(ProfileLibrary::select({"H"}),std::invalid_argument);
    EXPECT_THROW(ProfileLibrary::select({"IPE"},{"IPE_999"}),std::invalid_argument);
    EXPECT_THROW(ProfileLibrary::select({"IPE"},{"IPN_160"}),std::invalid_argument);
    EXPECT_THROW(ProfileLibrary::select({"HEA","HEB"},{"WF_325x300x15"}),std::invalid_argument);
    EXPECT_THROW(ProfileLibrary::select({"IPE"},{},"IPN_160"),std::invalid_argument);
    EXPECT_THROW(ProfileLibrary::select({"IPE"},{"IPE_200"},"IPE_160"),std::invalid_argument);
}

TEST(ProfileLibrary, MatcherDistinguishesNewFamiliesAndQuarterTurns) {
    const auto library=ProfileLibrary::select({"IPN","IPE","HEA","HEB"},
        {"IPN_160","IPE_160","IPE_200","IPE_600","HEA_160","HEA_200","HEB_160","HEB_200"});
    hb_perception::ProfileMatcher matcher;
    for (const auto& name:{"IPE_160","IPE_600","HEA_200","HEB_200"}) for (float angle:{.061f,1.621f}) {
        SCOPED_TRACE(std::string(name)+" angle="+std::to_string(angle));
        const auto truth=ProfileLibrary::find(name).value();
        hb_perception::SectionModel section;
        const Eigen::Matrix2f rotation=Eigen::Rotation2Df(angle).toRotationMatrix();
        for (const auto& primitive:truth.boundary) {
            const auto& l=std::get<hb_perception::LineSegment2D>(primitive);
            const int n=std::max(2,static_cast<int>((l.b-l.a).norm()/.002f));
            for (int i=0;i<=n;++i)
                section.points_2d.push_back(rotation*(l.a+(l.b-l.a)*(float(i)/n))+Eigen::Vector2f(.0137f,-.0092f));
        }
        const auto ranked=matcher.match(section,library);
        ASSERT_EQ(ranked.size(),library.size());
        EXPECT_EQ(ranked.front().profile.name,name);
        EXPECT_LT(ranked.front().rms_dist,.0005);
        EXPECT_GT(ranked.front().transform.linear().determinant(),.99);
    }
}
