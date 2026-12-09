#pragma once
#include "hb_robot_skills/motion/exploration_types.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace hb_robot_skills::motion {
inline bool withinJointEnvelope(const std::vector<double>& q,
                                const std::vector<double>& reference,
                                double max_joint, double max_total) {
    if (q.empty() || q.size()!=reference.size()) return false;
    double total=0;
    for (std::size_t i=0; i<q.size(); ++i) {
        // Do not wrap differences: a full wrist revolution is real travel.
        const double d=std::abs(q[i]-reference[i]);
        if (!std::isfinite(d) || d>max_joint) return false;
        total+=d;
    }
    return total<=max_total;
}

inline double viewSeparation(const Eigen::Isometry3d& a,
                             const Eigen::Isometry3d& b,
                             const Eigen::Vector3d& target) {
    const Eigen::Vector3d da=a.translation()-target, db=b.translation()-target;
    if (da.norm()<1e-6 || db.norm()<1e-6) return 0.0;
    // Rotating the camera in place does not create a new geometric baseline.
    return std::acos(std::clamp(da.normalized().dot(db.normalized()),-1.0,1.0));
}

inline double nearestViewSeparation(const ProfileInspectionRequest& r,
                                    const Eigen::Isometry3d& pose) {
    double separation=3.141592653589793;
    for (const auto& visited:r.visited_camera_poses)
        separation=std::min(separation, viewSeparation(pose,visited,r.target_world));
    return separation;
}

inline bool withinProfileViewEnvelope(const ProfileInspectionRequest& r,
                                      const Eigen::Isometry3d& pose) {
    if (!pose.matrix().allFinite()) return false;
    if ((pose.translation()-r.reference_camera_pose.translation()).norm()>r.max_home_distance_m)
        return false;
    const Eigen::Vector3d axis=r.world_from_member.linear().col(2).normalized();
    Eigen::Vector3d home=r.reference_camera_pose.translation()-r.target_world;
    Eigen::Vector3d view=pose.translation()-r.target_world;
    home-=home.dot(axis)*axis; view-=view.dot(axis)*axis;
    if (home.norm()<1e-6 || view.norm()<1e-6) return false;
    const double orbit=std::acos(std::clamp(home.normalized().dot(view.normalized()),-1.0,1.0));
    return orbit<=r.max_orbit_rad+1e-8;
}

struct ProfileViewSamples {
    std::vector<Eigen::Isometry3d> poses;
    std::size_t tested{0}, envelope_rejected{0}, diversity_rejected{0}, orientation_rejected{0};
};

inline ProfileViewSamples sampleProfileCameraPoses(const ProfileInspectionRequest& r) {
    ProfileViewSamples result;
    const Eigen::Vector3d axis=r.world_from_member.linear().col(2).normalized();
    const Eigen::Vector3d home=r.reference_camera_pose.translation()-r.target_world;
    const double axial=home.dot(axis);
    const Eigen::Vector3d radial_vector=home-axial*axis;
    const double home_radius=radial_vector.norm();
    if (!std::isfinite(home_radius) || home_radius<1e-6) return result;
    const Eigen::Vector3d radial=radial_vector/home_radius;
    const Eigen::Vector3d tangent=axis.cross(radial).normalized();
    // Keep the original requested ring. For distant/vertical members, the
    // optional second ring preserves the reachable home radius AND height.
    std::vector<std::pair<double,double>> rings{{r.cam_dist,0.0}};
    if (r.sample_home_distance &&
        (std::abs(home_radius-r.cam_dist)>1e-6 || std::abs(axial)>1e-6))
        rings.emplace_back(home_radius,axial);
    const std::array<double,9> angles{0.0,-r.max_orbit_rad,r.max_orbit_rad,
        -r.max_orbit_rad*.75,r.max_orbit_rad*.75,-r.max_orbit_rad*.5,r.max_orbit_rad*.5,
        -r.max_orbit_rad*.25,r.max_orbit_rad*.25};
    for (double theta:angles) for (const auto& ring:rings) {
        ++result.tested;
        Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
        pose.translation()=r.target_world+ring.second*axis+
            ring.first*(std::cos(theta)*radial+std::sin(theta)*tangent);
        const Eigen::Vector3d forward=(r.target_world-pose.translation()).normalized();
        Eigen::Vector3d up=r.reference_camera_pose.linear().col(2);
        up-=up.dot(forward)*forward;
        if (!up.allFinite() || up.norm()<1e-6) {++result.orientation_rejected;continue;}
        up.normalize();
        pose.linear().col(0)=forward;
        pose.linear().col(1)=up.cross(forward).normalized();
        pose.linear().col(2)=forward.cross(pose.linear().col(1)).normalized();
        if (!withinProfileViewEnvelope(r,pose)) {++result.envelope_rejected;continue;}
        if (nearestViewSeparation(r,pose)+1e-8<r.min_view_separation_rad) {
            ++result.diversity_rejected;continue;
        }
        result.poses.push_back(pose);
    }
    return result;
}
} // namespace hb_robot_skills::motion
