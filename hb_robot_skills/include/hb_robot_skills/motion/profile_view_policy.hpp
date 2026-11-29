#pragma once
#include "hb_robot_skills/motion/exploration_types.hpp"
#include <algorithm>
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
} // namespace hb_robot_skills::motion
