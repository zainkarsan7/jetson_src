#pragma once
#include <hb_robot_interfaces/action/inspect_cut.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

namespace hb_robot_skills {
struct InspectionReplyPayload {
  size_t diagnostic_cloud_bytes=0, diagnostic_laser_profiles=0, serialized_bytes=0;
};
// The action carries authoritative evidence, identity and completion only.
// Publish full clouds and laser profiles on their diagnostic topics BEFORE
// calling this. Keeping those blobs out of the RPC also bounds cached results.
inline InspectionReplyPayload compactInspectionReply(
    hb_robot_interfaces::action::InspectCut::Result& result) {
  InspectionReplyPayload payload;
  payload.diagnostic_cloud_bytes=result.kerf_cloud.data.size();
  payload.diagnostic_laser_profiles=result.laser_profiles.size();
  result.kerf_cloud=sensor_msgs::msg::PointCloud2{};
  result.laser_profiles.clear();
  rclcpp::Serialization<hb_robot_interfaces::action::InspectCut::Result> serializer;
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(&result,&serialized);
  payload.serialized_bytes=serialized.size();
  return payload;
}
}
