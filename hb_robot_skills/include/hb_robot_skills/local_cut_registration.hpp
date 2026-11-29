#pragma once
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace hb_robot_skills::local_registration {
using Vector6 = Eigen::Matrix<double,6,1>;
using Matrix6 = Eigen::Matrix<double,6,6>;
struct Step { Vector6 delta = Vector6::Zero(); unsigned rank = 0; };

// Point-to-plane ICP normal equations. Discard unobservable directions instead
// of letting a planar patch invent lateral translation/yaw. Those directions
// retain the supplied attitude/nominal prior. Rotation columns use metres.
inline Step observableStep(const Matrix6& h, const Vector6& b, double ratio=1e-3) {
  if (!h.allFinite() || !b.allFinite() || !(ratio>0 && ratio<1))
    throw std::invalid_argument("Invalid ICP normal equations");
  Eigen::SelfAdjointEigenSolver<Matrix6> eig(h);
  if (eig.info()!=Eigen::Success) throw std::runtime_error("ICP eigensolver failed");
  Step out;
  const double largest = eig.eigenvalues().maxCoeff();
  if (largest<=1e-12) return out;
  for (int i=0;i<6;++i) if (eig.eigenvalues()[i] > largest*ratio) {
    const auto axis=eig.eigenvectors().col(i);
    out.delta -= axis*(axis.dot(b)/eig.eigenvalues()[i]);
    ++out.rank;
  }
  return out;
}

inline Eigen::Matrix3d rollPitch(const Eigen::Quaterniond& q) {
  if (!q.coeffs().allFinite() || std::abs(q.norm()-1.0)>1e-3)
    throw std::invalid_argument("Invalid attitude quaternion");
  const auto r=q.toRotationMatrix();
  const double roll=std::atan2(r(2,1),r(2,2));
  const double pitch=std::atan2(-r(2,0),std::hypot(r(2,1),r(2,2)));
  return (Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY())*
          Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX())).toRotationMatrix();
}

// Orientations rotate physical-platform axes into the same gravity reference.
// No yaw estimate, pivot offset or translational measurement is implied.
inline Eigen::Matrix3d attitudePrior(const Eigen::Quaterniond& baseline,
                                    const Eigen::Quaterniond& current,
                                    const Eigen::Matrix3d& planning_from_platform) {
  return planning_from_platform * (rollPitch(current).transpose()*rollPitch(baseline)) *
      planning_from_platform.transpose();
}
} // namespace hb_robot_skills::local_registration
