#pragma once
#include "hb_robot_interfaces/msg/profile_estimate.hpp"
#include "hb_robot_perception/perception_types.hpp"
#include "hb_robot_perception/profile_types.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include <vector>

namespace hb_perception{

    class ProfileMatcher{
        public:

            struct Parameters{
                float pi = 3.141592653589f;
                bool reduce_symmetric_seeds = true;
                float inlier_tolerance = 0.005f;
                // i dont now what truncation dist does, like a threshold error
                float truncation_distance = 0.02f;
                float max_translation = 0.03f;
                float max_rotation = 10.0f * pi / 180.0f;
                float translation_step = 0.005f;
                float rotation_step = 2.0f * pi/180.0f;
                float section_voxel_m = 0.002f;
                float normal_weight_m = 0.02f;
                bool visibility_aware = true;
            };
            ProfileMatcher();
            explicit ProfileMatcher(const Parameters& params);

            std::vector<ProfileMatch> match(
                const SectionModel& section,
                const std::vector<ProfileModel>& candidates
            ) const;

            // Input has already been spatially sampled, with aligned metadata.
            ProfileMatch matchCandidate(const SectionModel& section, const ProfileModel& profile) const {
                return fitCand(section, profile);
            }

            ProfileMatch refineMatch(const SectionModel& section, const ProfileMatch& seed,
                                     float translation_bound = 0.01f,
                                     float rotation_bound = 0.08726646f) const;
            std::vector<ProfileSurfaceError> surfaceErrors(
                const SectionModel& section, const ProfileMatch& match) const;
            ProfileMatch evaluate(const SectionModel& section, const ProfileModel& profile,
                                  const Eigen::Isometry2f& transform) const {
                return evalTransform(section,profile,transform);
            }

            visualization_msgs::msg::MarkerArray getVisualization(
    const SectionModel& section,
    const std::vector<ProfileMatch>& matches,
    const std::string& frame_id,
    std::size_t max_matches) const;
                hb_robot_interfaces::msg::ProfileEstimate getProfileEstimateMsg(const std::string& planning_frame,const SectionModel& section, const ProfileMatch& match);
       
       
            Eigen::Isometry3f makeProfilePose(const SectionModel& section, const ProfileMatch& match);

       
                private:

          std::vector<Eigen::Isometry2f> canonicalTransforms(
        const SectionModel& section, const ProfileModel& profile) const;

        float transformCost(
    const SectionModel& section,
    const ProfileModel& profile,
    const Eigen::Isometry2f& transform) const;

            ProfileMatch fitCand(const SectionModel& section, 
            const ProfileModel& profile) const;

            ProfileMatch evalTransform(const SectionModel& section,
            const ProfileModel& profile,
        const Eigen::Isometry2f& transform) const;

            float pointToProfileDistance(
                const Eigen::Vector2f& point,
                const ProfileModel& profile,
                const Eigen::Isometry2f& profile_to_section) const;
            
            static float pointToLineSegmentDistance(
                const Eigen::Vector2f& point,
                const LineSegment2D& segment
            );
            // later add arcs

            static float pointToLineArcDistance(
                const Eigen::Vector2f& point,
                const ArcSegment2D& segment
            );

            static std::vector<Eigen::Vector2f>
            sampleProfileBoundary(
                const ProfileModel& profile,
                float arc_resolution=0.002f);

            

            Parameters params_;
    };





}
