#pragma once
#include "hb_robot_perception/workpiece_extractor.hpp"
#include "hb_robot_perception/profile_search.hpp"

namespace hb_perception {
struct MultiSectionConfig {
    std::vector<double> offsets_m{-0.06,-0.03,0.0,0.03,0.06};
    double center_offset_m=0.01;
    double thickness_m=0.015;
    double voxel_m=0.002;
    int max_points_per_section=240;
    int min_points_per_section=12;
    int target_sections=3;
    int coarse_points_per_section=0; // 0 retains the legacy full-cloud search
    int refine_top_n=5; // 0 refines all active candidates
    double agreement_translation_m=0.006;
    double agreement_rotation_rad=0.052359878;
};
struct SectionAgreement {
    double offset_m=0;
    std::size_t points=0;
    double rms_m=0;
    double translation_m=0;
    double rotation_rad=0;
};
struct MultiSectionFit {
    WorkpieceModel workpiece;
    SectionModel section;
    std::vector<ProfileMatch> matches;
    AxisDiagnostics axis;
    bool used_normal_axis=false;
    bool agreement_target_met=false;
    double max_translation_m=0;
    double max_rotation_rad=0;
    std::vector<SectionAgreement> sections;
    std::vector<ProfileSurfaceError> surfaces;
    std::vector<ProfileCandidateEvaluation> candidate_evaluations;
    std::size_t coarse_points=0;
};
std::optional<MultiSectionFit> fitProfileSections(
    const WorkpieceModel& workpiece, const std::vector<Eigen::Vector3f>& cameras,
    const std::vector<ProfileModel>& profiles, const ProfileMatcher& matcher,
    const MultiSectionConfig& config={}, const ProfileSearchProgress& progress={});
} // namespace hb_perception
