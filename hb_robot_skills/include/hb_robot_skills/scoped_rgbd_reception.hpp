#pragma once
#include <hb_robot_perception/cropped_rgbd_acquisition.hpp>
#include <stdexcept>

namespace hb_robot_skills {
// One receiver per inspection goal, retained across its views and retries.
// Destroying it joins its executor and detaches the DDS image subscription on
// every exit path. Merely ignoring image callbacks would still receive payloads.
class ScopedRGBDReception {
public:
  using Receiver = hb_perception::CroppedRGBDAcquisition;
  ScopedRGBDReception(std::unique_ptr<Receiver>& receiver, rclcpp::Node* node,
                      tf2_ros::Buffer* tf, const std::string& frame,
                      const std::string& topic) : receiver_(receiver) {
    if (receiver_) throw std::logic_error("RGBD reception already active");
    receiver_ = std::make_unique<Receiver>(node, tf, frame, Receiver::Mode::CaptureWindow, topic);
  }
  ~ScopedRGBDReception() { receiver_.reset(); }
  ScopedRGBDReception(const ScopedRGBDReception&) = delete;
  ScopedRGBDReception& operator=(const ScopedRGBDReception&) = delete;
private:
  std::unique_ptr<Receiver>& receiver_;
};
} // namespace hb_robot_skills
