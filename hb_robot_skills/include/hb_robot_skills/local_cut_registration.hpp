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

struct DepthFit {
  double offset=0, rms=0, inlier_fraction=0;
  size_t inliers=0;
};
// A one-dimensional surface offset. Outliers do not create a rotation or a
// tangential translation. RMS is evaluated after fitting the retained samples.
inline DepthFit fitDepthOffset(std::vector<double> offsets,double rms_limit) {
  offsets.erase(std::remove_if(offsets.begin(),offsets.end(),[](double x){return !std::isfinite(x);}),offsets.end());
  if(offsets.empty() || !std::isfinite(rms_limit) || rms_limit<=0)
    throw std::invalid_argument("No finite surface depths or invalid RMS limit");
  const auto median=[](std::vector<double> x) {
    std::sort(x.begin(),x.end());const size_t n=x.size();
    return n%2 ? x[n/2] : .5*(x[n/2-1]+x[n/2]);
  };
  const double center=median(offsets);
  std::vector<double> deviation;deviation.reserve(offsets.size());
  for(double x:offsets) deviation.push_back(std::abs(x-center));
  const double band=std::clamp(3*1.4826*median(deviation),0.001,std::max(0.001,2*rms_limit));
  DepthFit fit;
  for(double x:offsets) if(std::abs(x-center)<=band) {fit.offset+=x;++fit.inliers;}
  if(!fit.inliers) throw std::runtime_error("Depth fit rejected: no dominant surface depth layer");
  fit.offset/=fit.inliers;
  for(double x:offsets) if(std::abs(x-center)<=band) fit.rms+=(x-fit.offset)*(x-fit.offset);
  fit.rms=std::sqrt(fit.rms/fit.inliers);
  fit.inlier_fraction=double(fit.inliers)/offsets.size();
  return fit;
}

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
