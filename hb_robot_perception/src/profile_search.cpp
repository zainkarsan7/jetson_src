#include "hb_robot_perception/profile_search.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace hb_perception {
namespace {
bool better(const ProfileMatch& a, const ProfileMatch& b) {
    if (std::isfinite(a.fit_cost)!=std::isfinite(b.fit_cost)) return std::isfinite(a.fit_cost);
    if (a.fit_cost!=b.fit_cost && std::isfinite(a.fit_cost)) return a.fit_cost<b.fit_cost;
    if (a.inlier_fraction!=b.inlier_fraction) return a.inlier_fraction>b.inlier_fraction;
    return a.profile.name<b.profile.name;
}
double elapsed(const std::chrono::steady_clock::time_point& start) {
    return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
}
}
ProfileSearchResult searchProfiles(const SectionModel& full, const SectionModel& coarse,
    const std::vector<ProfileModel>& profiles, const ProfileMatcher& matcher,
    std::size_t refine_top_n, const ProfileSearchProgress& progress) {
    ProfileSearchResult result;
    if (full.points_2d.empty() || coarse.points_2d.empty()) return result;
    for (const auto& profile:profiles) {
        const auto start=std::chrono::steady_clock::now();
        ProfileCandidateEvaluation candidate;
        candidate.coarse=matcher.matchCandidate(coarse,profile);
        candidate.coarse_ms=elapsed(start);
        candidate.full=matcher.evaluate(full,profile,candidate.coarse.transform);
        result.candidates.push_back(std::move(candidate));
        if (progress) progress("coarse",result.candidates.back(),result.candidates.size(),profiles.size());
    }
    std::vector<std::size_t> indices(result.candidates.size());
    std::iota(indices.begin(),indices.end(),0);
    std::stable_sort(indices.begin(),indices.end(),[&](auto a,auto b) {
        return better(result.candidates[a].coarse,result.candidates[b].coarse);
    });
    for (std::size_t i=0;i<indices.size();++i) result.candidates[indices[i]].coarse_rank=i+1;
    std::size_t refined=0;
    const auto refine=[&](std::size_t index) {
        auto& candidate=result.candidates[index];
        if (candidate.refined) return;
        const auto start=std::chrono::steady_clock::now();
        const auto fitted=matcher.refineMatch(full,candidate.full);
        if (better(fitted,candidate.full)) candidate.full=fitted;
        candidate.refine_ms=elapsed(start); candidate.refined=true; ++refined;
        if (progress) progress("full_refine",candidate,refined,profiles.size());
    };
    const auto count=refine_top_n==0?indices.size():std::min(indices.size(),refine_top_n);
    for (std::size_t i=0;i<count;++i) refine(indices[i]);
    const auto rank_full=[&]() {
        std::stable_sort(indices.begin(),indices.end(),[&](auto a,auto b) {
            return better(result.candidates[a].full,result.candidates[b].full);
        });
    };
    // Full-cloud re-scoring can reorder the coarse shortlist. Never publish an
    // unrefined leading candidate/runner-up just because it was outside top N.
    for (;;) {
        rank_full();
        bool promoted=false;
        for (std::size_t i=0;i<std::min<std::size_t>(2,indices.size());++i)
            if (!result.candidates[indices[i]].refined) {refine(indices[i]);promoted=true;}
        if (!promoted) break;
    }
    for (std::size_t i=0;i<indices.size();++i) {
        auto& candidate=result.candidates[indices[i]];
        candidate.full_rank=i+1;result.matches.push_back(candidate.full);
    }
    return result;
}

std::vector<std::string> retainProfileNames(const std::vector<ProfileMatch>& ranked,
    double fraction, std::size_t minimum) {
    if (!std::isfinite(fraction) || fraction<=0 || fraction>1 || minimum<2)
        throw std::invalid_argument("candidate retention needs fraction in (0,1] and minimum >= 2");
    std::vector<std::string> names;
    const auto count=std::min(ranked.size(),std::max(minimum,
        static_cast<std::size_t>(std::ceil(fraction*ranked.size()))));
    for (std::size_t i=0;i<count;++i) names.push_back(ranked[i].profile.name);
    return names;
}
} // namespace hb_perception
