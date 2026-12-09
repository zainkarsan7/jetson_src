#pragma once
#include "hb_robot_perception/profile_multisection.hpp"

namespace hb_perception {
struct ProfileClusteringConfig {
    bool enabled=true;
    double connection_scale=0.5; // fraction of hypot(profile.height, profile.width)
    // Reuse the inspection's existing quality targets for union selection.
    double minimum_added_support=0.6;
    double seed_rms_allowance_m=0.004;
    double normal_weight_m=0.02;
};
struct ProfileClusterProposal {
    std::vector<std::size_t> components; // component 0 is always the original
    double radius_m=0;
    double max_gap_m=0;
};
double profileConnectionRadius(const ProfileModel&, double scale);
std::vector<ProfileClusterProposal> profileClusterProposals(
    const std::vector<WorkpieceModel>&, const std::vector<ProfileModel>&, double scale);
struct ClusteredProfileFit {
    MultiSectionFit fit;
    PointCloud::ConstPtr original_cloud;
    std::string comparison;
    std::size_t selected_components=1;
};
using ClusterComparisonLog=std::function<void(const std::string&)>;
std::optional<ClusteredProfileFit> fitProfileClusters(
    const PointCloud::ConstPtr&, float voxel_m, const std::vector<Eigen::Vector3f>& cameras,
    const std::vector<ProfileModel>&, const ProfileMatcher&, const MultiSectionConfig&,
    const ProfileClusteringConfig& = {}, const ProfileSearchProgress& = {},
    const ClusterComparisonLog& = {});
} // namespace hb_perception
