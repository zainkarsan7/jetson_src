#include <gtest/gtest.h>
#include "hb_robot_perception/profile_matcher.hpp"
#include "hb_robot_perception/profile_library.hpp"
#include "hb_robot_perception/profile_selection.hpp"

namespace {
hb_perception::SectionModel observed(const hb_perception::ProfileModel& profile,
                                     float angle, bool reflected=false) {
    hb_perception::SectionModel s;
    Eigen::Matrix2f rotation=Eigen::Rotation2Df(angle).toRotationMatrix();
    if (reflected) rotation.col(0)*=-1;
    for (const auto& primitive:profile.boundary) {
        const auto* l=std::get_if<hb_perception::LineSegment2D>(&primitive);
        if (!l) continue;
        const int n=std::max(2,static_cast<int>((l->b-l->a).norm()/0.002f));
        for (int i=0;i<=n;++i)
            s.points_2d.push_back(rotation*(l->a+(l->b-l->a)*(float(i)/n))+Eigen::Vector2f(0.0137f,-0.0092f));
    }
    return s;
}
}

TEST(ProfileSelection, FullSectionsDistinguishBothSizesAndQuarterTurn) {
    const auto library=hb_perception::ProfileLibrary::ipnProfiles();
    hb_perception::ProfileMatcher matcher;
    for (const auto& truth:library) for (float angle:{0.061f,1.621f}) {
        SCOPED_TRACE(truth.name+" angle="+std::to_string(angle));
        const auto ranked=matcher.match(observed(truth,angle),library);
        ASSERT_EQ(ranked.size(),library.size());
        EXPECT_EQ(ranked[0].profile.name,truth.name);
        EXPECT_LT(ranked[0].rms_dist,0.0005);
        EXPECT_TRUE(hb_perception::profileIdentitySeparated(ranked,0.00075,0.15));
        EXPECT_GT(ranked[0].transform.linear().determinant(),0.99f);
    }
}

TEST(ProfileSelection, SingleWebPatchDoesNotIdentifyNominalSize) {
    hb_perception::SectionModel section;
    // A partial web does not expose either flange or the beam's total height.
    for (int i=0;i<51;++i) section.points_2d.emplace_back(0.00315f,-0.025f+i*0.001f);
    hb_perception::ProfileMatcher matcher;
    const auto ranked=matcher.match(section,hb_perception::ProfileLibrary::ipnProfiles());
    ASSERT_GE(ranked.size(),2u);
    EXPECT_LT(ranked[0].rms_dist,0.001);
    EXPECT_LT(ranked[1].rms_dist,0.001);
    EXPECT_FALSE(hb_perception::profileIdentitySeparated(ranked,0.00075,0.15));
}

TEST(ProfileSelection, SymmetryPruningPreservesFitForAllQuarterTurnsAndReflections) {
    const auto library=hb_perception::ProfileLibrary::ipnProfiles();
    hb_perception::ProfileMatcher reduced;
    hb_perception::ProfileMatcher::Parameters exhaustive_parameters;
    exhaustive_parameters.reduce_symmetric_seeds=false;
    hb_perception::ProfileMatcher exhaustive(exhaustive_parameters);
    for (float angle:{0.04f,1.61f,3.18f,4.75f}) for (bool mirror:{false,true}) {
        const auto section=observed(library.front(),angle,mirror);
        const auto a=reduced.match(section,library), b=exhaustive.match(section,library);
        ASSERT_EQ(a.front().profile.name,b.front().profile.name);
        EXPECT_NEAR(a.front().rms_dist,b.front().rms_dist,0.00015);
        EXPECT_GT(a.front().transform.linear().determinant(),0.99f);
    }
}

TEST(ProfileSelection, AmbiguityMarginIsAbsoluteAndRelative) {
    std::vector<hb_perception::ProfileMatch> ranked(2);
    ranked[0].rms_dist=0.0039f;ranked[1].rms_dist=0.0040f;
    EXPECT_FALSE(hb_perception::profileIdentitySeparated(ranked,0.00075,0.15));
    ranked[0].rms_dist=0.001f;
    EXPECT_TRUE(hb_perception::profileIdentitySeparated(ranked,0.00075,0.15));
}
