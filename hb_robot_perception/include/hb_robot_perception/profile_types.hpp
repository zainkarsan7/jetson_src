#pragma once

#include "hb_robot_perception/perception_types.hpp"
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <limits>
#include <string>
#include <vector>
#include <variant>

namespace hb_perception{

    enum class ProfileFamily{
        Unknown,
        IPN,
        IPE,
        Circular,
        Rectangular
    };

    enum class ProfileCutFeatureType{
        Unknown, 
        Flange,
        Web
    };

    struct ProfileCutFeature{
        std::string name;
        ProfileCutFeatureType type  = ProfileCutFeatureType::Unknown;
        Eigen::Vector2f start = Eigen::Vector2f::Zero();
        Eigen::Vector2f end = Eigen::Vector2f::Zero();
        Eigen::Vector2f outward_normal = Eigen::Vector2f::UnitY();
    };

    struct LineSegment2D{
        Eigen::Vector2f a = Eigen::Vector2f::Zero();
        Eigen::Vector2f b = Eigen::Vector2f::Zero();
    };
    struct ArcSegment2D{
        Eigen::Vector2f center = Eigen::Vector2f::Zero();
        float start  = 0.0f;
        float end    = 0.0f;
        float radius = 0.0f;

    };


    using ProfilePrimitive = std::variant<LineSegment2D, ArcSegment2D>;

    struct ProfileModel{

        std::string name;
        ProfileFamily family = ProfileFamily::Unknown;
        std::vector<ProfilePrimitive> boundary;
        std::vector<ProfileCutFeature> cut_features;
        float height = 0.0;
        float width = 0.0;
    };

    

    

    struct ProfileMatch{
        ProfileModel profile;
        Eigen::Isometry2f transform  = Eigen::Isometry2f::Identity();
        std::vector<float> residuals;
        float rms_dist = std::numeric_limits<float>::infinity();
        // points that are close enough to the profile as fraction of total points
        float inlier_fraction = 0.0f;
        
        float score = 0.0f;
        float fit_cost = std::numeric_limits<float>::infinity();
    };

    struct ProfileSurfaceError {
        std::size_t boundary_index = 0;
        std::size_t points = 0;
        bool visible = true;
        float signed_mean_m = 0.0f;
        float rms_m = 0.0f;
        float normal_error_deg = 0.0f;
    };

    




    
}
