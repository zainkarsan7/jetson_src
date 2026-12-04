#pragma once
#include <sensor_msgs/msg/camera_info.hpp>
#include <Eigen/Core>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

namespace hb_perception {
// RGB-D is registered to the RAW RGB grid, not rectified. K already describes
// that grid (including any principal-point shift from the driver's crop).
class RawCameraProjection {
public:
  explicit RawCameraProjection(const sensor_msgs::msg::CameraInfo& info) : k_(info.k) {
    if (!std::all_of(k_.begin(),k_.end(),[](double x){return std::isfinite(x);}) ||
        k_[0]<=0 || k_[4]<=0 || k_[1]!=0 || k_[3]!=0 || k_[6]!=0 || k_[7]!=0 || k_[8]!=1)
      throw std::invalid_argument("Invalid raw RGB camera matrix");
    if (!info.d.empty()) {
      if (!std::all_of(info.d.begin(),info.d.end(),[](double x){return std::isfinite(x);}))
        throw std::invalid_argument("Nonfinite RGB distortion");
      const bool distorted=std::any_of(info.d.begin(),info.d.end(),[](double x){return x!=0;});
      if (distorted && !((info.distortion_model=="plumb_bob" && info.d.size()==5) ||
                        (info.distortion_model=="rational_polynomial" && info.d.size()==8)))
        throw std::invalid_argument("Unsupported raw RGB distortion model");
      if (distorted) std::copy(info.d.begin(),info.d.end(),d_.begin());
    }
  }
  Eigen::Vector2d project(const Eigen::Vector3d& p) const {
    if (!p.allFinite() || p.z()<=0) return Eigen::Vector2d::Constant(std::numeric_limits<double>::quiet_NaN());
    const double x=p.x()/p.z(),y=p.y()/p.z(),r2=x*x+y*y,r4=r2*r2,r6=r4*r2;
    const double radial=(1+d_[0]*r2+d_[1]*r4+d_[4]*r6)/(1+d_[5]*r2+d_[6]*r4+d_[7]*r6);
    return {k_[0]*(x*radial+2*d_[2]*x*y+d_[3]*(r2+2*x*x))+k_[2],
            k_[4]*(y*radial+d_[2]*(r2+2*y*y)+2*d_[3]*x*y)+k_[5]};
  }
  const std::array<double,9>& k() const {return k_;}
  const std::array<double,8>& d() const {return d_;}
private:
  std::array<double,9> k_;
  std::array<double,8> d_{};
};

struct RawCameraRays {
  std::uint32_t width=0,height=0;
  std::vector<Eigen::Vector2f> xy;
  Eigen::Vector3d ray(std::uint32_t u,std::uint32_t v) const {
    if (u>=width || v>=height) throw std::out_of_range("RGB ray outside image");
    const auto& p=xy[std::size_t(v)*width+u];return {p.x(),p.y(),1.0};
  }
};

// One bounded cache per worker. No per-frame undistortion or global lock on the
// cloud-processing path. Existing callers retain the table during replacement.
inline std::shared_ptr<const RawCameraRays> rawCameraRays(const sensor_msgs::msg::CameraInfo& info) {
  struct Cache {sensor_msgs::msg::CameraInfo info;std::shared_ptr<const RawCameraRays> rays;};
  static thread_local Cache cache;
  if (cache.rays && cache.info.width==info.width && cache.info.height==info.height &&
      cache.info.k==info.k && cache.info.d==info.d && cache.info.distortion_model==info.distortion_model)
    return cache.rays;
  const RawCameraProjection model(info);
  const std::size_t size=std::size_t(info.width)*info.height;
  if (!size || size>4000000) throw std::invalid_argument("Invalid RGB ray table dimensions");
  auto rays=std::make_shared<RawCameraRays>();rays->width=info.width;rays->height=info.height;
  rays->xy.resize(size);
  const bool distorted=std::any_of(model.d().begin(),model.d().end(),[](double x){return x!=0;});
  if (distorted) {
    std::vector<cv::Point2d> pixels,normalized;pixels.reserve(size);
    for(std::uint32_t v=0;v<info.height;++v) for(std::uint32_t u=0;u<info.width;++u) pixels.emplace_back(u,v);
    cv::undistortPoints(pixels,normalized,cv::Matx33d(model.k().data()),cv::Mat(model.d()),
        cv::noArray(),cv::noArray(),cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,40,1e-12));
    for(std::size_t i=0;i<size;++i) {
      const auto p=normalized[i];const auto back=model.project({p.x,p.y,1});
      // Bad inversion produces missing evidence, never a plausible displaced point.
      const bool valid=back.allFinite() && (back-Eigen::Vector2d(pixels[i].x,pixels[i].y)).norm()<0.01;
      rays->xy[i]=valid?Eigen::Vector2f(p.x,p.y):Eigen::Vector2f::Constant(std::numeric_limits<float>::quiet_NaN());
    }
  } else {
    for(std::uint32_t v=0;v<info.height;++v) for(std::uint32_t u=0;u<info.width;++u)
      rays->xy[std::size_t(v)*info.width+u]={(u-info.k[2])/info.k[0],(v-info.k[5])/info.k[4]};
  }
  cache.info=info;cache.rays=rays;return rays;
}
}  // namespace hb_perception
