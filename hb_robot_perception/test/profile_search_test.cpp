#include <gtest/gtest.h>
#include "hb_robot_perception/profile_search.hpp"
#include "hb_robot_perception/profile_library.hpp"
#include <set>

using namespace hb_perception;
namespace {
SectionModel observe(const ProfileModel& profile, float spacing, float angle=.061f) {
    SectionModel section;
    const Eigen::Matrix2f rotation=Eigen::Rotation2Df(angle).toRotationMatrix();
    for (const auto& primitive:profile.boundary) {
        const auto& line=std::get<LineSegment2D>(primitive);
        const int n=std::max(2,int((line.b-line.a).norm()/spacing));
        const Eigen::Vector2f d=(line.b-line.a).normalized();
        for (int i=0;i<n;++i) {
            section.points_2d.push_back(rotation*(line.a+(line.b-line.a)*(float(i)/n))+Eigen::Vector2f(.0137f,-.0092f));
            section.normals_2d.push_back(rotation*Eigen::Vector2f(-d.y(),d.x()));
        }
    }
    section.point_weights.assign(section.points_2d.size(),1.0f/section.points_2d.size());
    return section;
}
}

TEST(ProfileSearch, FullScoresAreComparableAndLeadingPairIsRefined) {
    const auto profiles=ProfileLibrary::select({"IPN","IPE","HEA","HEB"},
        {"IPN_160","IPE_160","IPE_200","IPE_600","HEA_160","HEA_200","HEB_160","HEB_200"});
    ProfileMatcher matcher;
    for (const auto& name:{"IPN_160","IPE_160","IPE_600","HEA_200"}) for (float angle:{.061f,1.621f}) {
        SCOPED_TRACE(std::string(name)+" angle="+std::to_string(angle));
        const auto model=ProfileLibrary::find(name).value();
        const auto full=observe(model,.002f,angle), coarse=observe(model,.008f,angle);
        std::size_t coarse_calls=0,refine_calls=0;
        const auto result=searchProfiles(full,coarse,profiles,matcher,3,
            [&](const char* stage,const auto&,std::size_t,std::size_t) {
                if (std::string(stage)=="coarse") ++coarse_calls;else ++refine_calls;
            });
        const auto exhaustive=matcher.match(full,profiles);
        ASSERT_EQ(result.matches.size(),profiles.size());
        EXPECT_EQ(coarse_calls,profiles.size()); EXPECT_GE(refine_calls,3u);
        EXPECT_EQ(result.matches.front().profile.name,name);
        EXPECT_EQ(exhaustive.front().profile.name,name);
        EXPECT_LT(result.matches.front().rms_dist,.001);
        EXPECT_NEAR(result.matches.front().fit_cost,exhaustive.front().fit_cost,.0008);
        std::set<std::size_t> coarse_ranks,full_ranks;
        for (const auto& candidate:result.candidates) {
            EXPECT_TRUE(coarse_ranks.insert(candidate.coarse_rank).second);
            EXPECT_TRUE(full_ranks.insert(candidate.full_rank).second);
            const auto evaluated=matcher.evaluate(full,candidate.full.profile,candidate.full.transform);
            EXPECT_NEAR(evaluated.fit_cost,candidate.full.fit_cost,1e-7);
            EXPECT_NEAR(evaluated.score,candidate.full.score,1e-7);
            if (candidate.full_rank<=2) EXPECT_TRUE(candidate.refined);
        }
    }
}

TEST(ProfileSearch, FullScoredChallengersArePromotedAndZeroRefinesAll) {
    const auto profiles=ProfileLibrary::select({"IPN","IPE"},{"IPN_160","IPE_160","IPE_200"});
    const auto full=observe(*ProfileLibrary::find("IPN_160"),.004f);
    const auto coarse=observe(*ProfileLibrary::find("IPE_200"),.01f);
    const auto result=searchProfiles(full,coarse,profiles,ProfileMatcher(),1);
    ASSERT_EQ(result.candidates.size(),3u);
    EXPECT_GE(std::count_if(result.candidates.begin(),result.candidates.end(),[](const auto& c){return c.refined;}),2);
    for (const auto& c:result.candidates) if (c.full_rank<=2) EXPECT_TRUE(c.refined);
    const auto all=searchProfiles(full,coarse,profiles,ProfileMatcher(),0);
    for (const auto& c:all.candidates) EXPECT_TRUE(c.refined);
    EXPECT_TRUE(searchProfiles({},coarse,profiles,ProfileMatcher(),2).matches.empty());
}

TEST(ProfileSearch, RetentionIsOptionalBoundedAndDoesNotManufactureOneCandidate) {
    std::vector<ProfileMatch> ranked;
    for (const auto& profile:ProfileLibrary::flangedProfiles()) {
        ProfileMatch match;match.profile=profile;ranked.push_back(match);
    }
    EXPECT_EQ(retainProfileNames(ranked,1.0,2).size(),29u);
    for (std::size_t expected:{15,8,4,2,2}) {
        const auto names=retainProfileNames(ranked,.5,2);
        EXPECT_EQ(names.size(),expected);
        ranked.resize(names.size());
    }
    ranked.resize(1);EXPECT_EQ(retainProfileNames(ranked,.5,2).size(),1u);
    EXPECT_THROW(retainProfileNames(ranked,0,2),std::invalid_argument);
    EXPECT_THROW(retainProfileNames(ranked,1.1,2),std::invalid_argument);
    EXPECT_THROW(retainProfileNames(ranked,.5,1),std::invalid_argument);
}
