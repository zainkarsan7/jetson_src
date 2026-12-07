#pragma once
#include "hb_robot_perception/profile_matcher.hpp"
#include <functional>

namespace hb_perception {
struct ProfileCandidateEvaluation {
    ProfileMatch coarse;
    ProfileMatch full;
    bool refined=false;
    std::size_t coarse_rank=0, full_rank=0;
    double coarse_ms=0, refine_ms=0;
};
using ProfileSearchProgress = std::function<void(
    const char*, const ProfileCandidateEvaluation&, std::size_t, std::size_t)>;
struct ProfileSearchResult {
    std::vector<ProfileMatch> matches;
    std::vector<ProfileCandidateEvaluation> candidates;
};
// Coarse fit every active model, full-score every coarse pose, then refine top N.
// If a full-scored challenger enters the leading pair, refine it too.
// N=0 refines all. No squared-error budget or acceptance-threshold pruning.
ProfileSearchResult searchProfiles(const SectionModel& full, const SectionModel& coarse,
    const std::vector<ProfileModel>& profiles, const ProfileMatcher& matcher,
    std::size_t refine_top_n, const ProfileSearchProgress& progress={});

// A per-goal heuristic shortlist, not evidence of identity. Fraction=1 disables.
std::vector<std::string> retainProfileNames(const std::vector<ProfileMatch>& ranked,
    double fraction, std::size_t minimum);
} // namespace hb_perception
