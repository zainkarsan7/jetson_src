// Copyright (c) 2026. Licensed under the MIT License.
#include "azure_kinect_ros2_driver_codex/rgb_ir_correction.h"
#include <opencv2/core.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace azure_kinect_ros2_driver_codex
{
tf2::Transform sdkTransform(const k4a_calibration_extrinsics_t& e)
{
  return tf2::Transform(tf2::Matrix3x3(e.rotation[0], e.rotation[1], e.rotation[2],
      e.rotation[3], e.rotation[4], e.rotation[5], e.rotation[6], e.rotation[7], e.rotation[8]),
      tf2::Vector3(e.translation[0] * 0.001, e.translation[1] * 0.001, e.translation[2] * 0.001));
}
k4a_calibration_extrinsics_t sdkExtrinsics(const tf2::Transform& t)
{
  k4a_calibration_extrinsics_t e{};
  for (int i = 0; i < 3; ++i)
  {
    e.translation[i] = static_cast<float>(t.getOrigin()[i] * 1000.0);
    for (int j = 0; j < 3; ++j) e.rotation[3 * i + j] = static_cast<float>(t.getBasis()[i][j]);
  }
  return e;
}
namespace
{
std::vector<double> readVector(const cv::FileStorage& f, const std::string& key, std::size_t n)
{
  std::vector<double> v;
  if (!f[key].isSeq()) throw std::invalid_argument("RGB/IR correction: missing array " + key);
  f[key] >> v;
  if (v.size() != n || !std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); }))
    throw std::invalid_argument("RGB/IR correction: invalid array " + key);
  return v;
}
tf2::Transform readTransform(const cv::FileStorage& f, const std::string& prefix)
{
  auto r = readVector(f, prefix + "_rotation", 9);
  auto t = readVector(f, prefix + "_translation_m", 3);
  const cv::Matx33d rotation(r.data());
  if (cv::norm(rotation.t() * rotation - cv::Matx33d::eye()) > 1e-5 ||
      std::abs(cv::determinant(rotation) - 1.0) > 1e-5)
    throw std::invalid_argument("RGB/IR correction: rotation must be a proper orthonormal matrix");
  return tf2::Transform(tf2::Matrix3x3(r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8]),
                        tf2::Vector3(t[0], t[1], t[2]));
}
void verifyCamera(const cv::FileStorage& f, const std::string& name, const k4a_calibration_camera_t& c)
{
  const auto& p = c.intrinsics.parameters.param;
  const auto intrinsics = readVector(f, name + "_intrinsics", 12);
  const std::array<double, 12> actual{{p.fx, p.fy, p.cx, p.cy, p.k1, p.k2, p.p1, p.p2,
                                      p.k3, p.k4, p.k5, p.k6}};
  for (std::size_t i = 0; i < actual.size(); ++i)
    if (std::abs(actual[i] - intrinsics[i]) > 1e-5)
      throw std::invalid_argument("RGB/IR correction: factory " + name + " intrinsics fingerprint mismatch");
  if (int(f[name + "_width"]) != c.resolution_width || int(f[name + "_height"]) != c.resolution_height ||
      c.intrinsics.type != K4A_CALIBRATION_LENS_DISTORTION_MODEL_BROWN_CONRADY ||
      std::abs(p.codx) > 1e-8 || std::abs(p.cody) > 1e-8)
    throw std::invalid_argument("RGB/IR correction: unsupported " + name + " camera model/resolution");
}
}  // namespace

RgbIrCorrection applyRgbIrCorrection(k4a_calibration_t& calibration, const std::string& path)
{
  if (path.empty()) return {};
  cv::FileStorage f(path, cv::FileStorage::READ);
  if (!f.isOpened()) throw std::invalid_argument("Cannot read RGB/IR correction: " + path);
  if (int(f["schema_version"]) != 1 || std::string(f["direction"]) != "rgb_from_depth")
    throw std::invalid_argument("RGB/IR correction: unsupported schema/direction");
  if (std::string(f["depth_mode"]) != "NFOV_UNBINNED" ||
      std::string(f["color_resolution"]) != "720P" ||
      calibration.depth_mode != K4A_DEPTH_MODE_NFOV_UNBINNED ||
      calibration.color_resolution != K4A_COLOR_RESOLUTION_720P)
    throw std::invalid_argument("RGB/IR correction: candidate validated only for NFOV_UNBINNED / 720P");
  verifyCamera(f, "depth", calibration.depth_camera_calibration);
  verifyCamera(f, "rgb", calibration.color_camera_calibration);
  RgbIrCorrection result;
  result.id = std::string(f["id"]);
  if (result.id.empty()) throw std::invalid_argument("RGB/IR correction: missing id");
  const auto factory = sdkTransform(calibration.extrinsics[K4A_CALIBRATION_TYPE_DEPTH][K4A_CALIBRATION_TYPE_COLOR]);
  const auto expected = readTransform(f, "factory_rgb_from_depth");
  // Saved startup printout is rounded; tolerate 2 micrometres / ~2 microradians.
  if ((factory.getOrigin() - expected.getOrigin()).length() > 2e-6)
    throw std::invalid_argument("RGB/IR correction: factory extrinsics fingerprint mismatch");
  for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j)
    if (std::abs(factory.getBasis()[i][j] - expected.getBasis()[i][j]) > 2e-6)
      throw std::invalid_argument("RGB/IR correction: factory rotation fingerprint mismatch");
  const auto fitted = readTransform(f, "rgb_from_depth");
  const auto delta = fitted * factory.inverse();
  if (delta.getOrigin().length() > 0.05 || delta.getRotation().getAngleShortestPath() > 0.087266463)
    throw std::invalid_argument("RGB/IR correction exceeds 50 mm / 5 degree integration bounds (check units)");

  // Keep RGB and both IMUs fixed in the hand-eye frame; change only native depth's pose.
  // SDK indexes extrinsics[source][target], with translations in millimetres.
  auto corrected = calibration;
  std::array<tf2::Transform, K4A_CALIBRATION_TYPE_NUM> rgb_from_sensor;
  for (int s = 0; s < K4A_CALIBRATION_TYPE_NUM; ++s)
    rgb_from_sensor[s] = sdkTransform(calibration.extrinsics[s][K4A_CALIBRATION_TYPE_COLOR]);
  rgb_from_sensor[K4A_CALIBRATION_TYPE_COLOR].setIdentity();
  rgb_from_sensor[K4A_CALIBRATION_TYPE_DEPTH] = fitted;
  for (int source = 0; source < K4A_CALIBRATION_TYPE_NUM; ++source)
    for (int target = 0; target < K4A_CALIBRATION_TYPE_NUM; ++target)
      corrected.extrinsics[source][target] = sdkExtrinsics(
          rgb_from_sensor[target].inverse() * rgb_from_sensor[source]);
  // Camera-specific extrinsics use the SDK's common calibration reference.
  corrected.depth_camera_calibration.extrinsics = sdkExtrinsics(
      fitted.inverse() * sdkTransform(calibration.color_camera_calibration.extrinsics));
  result.depth_anchor_delta = factory.inverse() * fitted;
  calibration = corrected;  // Commit only after every validation has passed.
  return result;
}
}  // namespace azure_kinect_ros2_driver_codex
