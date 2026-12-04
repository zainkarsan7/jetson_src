// Copyright (c) 2026. Licensed under the MIT License.
#pragma once
#include <k4a/k4a.h>
#include <tf2/LinearMath/Transform.h>
#include <string>

namespace azure_kinect_ros2_driver_codex
{
struct RgbIrCorrection
{
  std::string id;
  // B<-D_new = B<-D_factory * depth_anchor_delta. This preserves B<-RGB.
  tf2::Transform depth_anchor_delta = tf2::Transform::getIdentity();
};

tf2::Transform sdkTransform(const k4a_calibration_extrinsics_t& extrinsics);
k4a_calibration_extrinsics_t sdkExtrinsics(const tf2::Transform& transform);

// Empty path is an exact no-op. A requested, invalid correction throws; never
// silently fall back to factory calibration under the same frame names.
// Must run BEFORE constructing k4a::transformation (which copies calibration).
RgbIrCorrection applyRgbIrCorrection(k4a_calibration_t& calibration, const std::string& path);
}  // namespace azure_kinect_ros2_driver_codex
