#pragma once

#include "hb_robot_interfaces/isolated_callback_node.hpp"
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <string>
#include <thread>

namespace hb_robot_skills {

// Inspection's temporary object consists exclusively of spheres. Compare the
// actual geometry, not just its ID: an older view has the same object ID.
inline bool sameInspectionSpheres(const moveit_msgs::msg::CollisionObject& expected,
                                  const moveit_msgs::msg::CollisionObject& actual) {
  auto frame=[](std::string value) { if(!value.empty() && value.front()=='/') value.erase(0,1); return value; };
  if(expected.id!=actual.id || frame(expected.header.frame_id)!=frame(actual.header.frame_id) ||
     expected.primitives.empty() || expected.primitives.size()!=actual.primitives.size() ||
     expected.primitive_poses.size()!=expected.primitives.size() ||
     actual.primitive_poses.size()!=actual.primitives.size() ||
     !expected.meshes.empty() || !actual.meshes.empty() ||
     !expected.planes.empty() || !actual.planes.empty()) return false;
  auto objectPose=[](const geometry_msgs::msg::Pose& pose, Eigen::Isometry3d& transform) {
    Eigen::Quaterniond q(pose.orientation.w,pose.orientation.x,pose.orientation.y,pose.orientation.z);
    transform=Eigen::Isometry3d::Identity();
    transform.translation()=Eigen::Vector3d(pose.position.x,pose.position.y,pose.position.z);
    if(!transform.translation().allFinite() || !q.coeffs().allFinite() || q.norm()<1e-9) return false;
    transform.linear()=q.normalized().toRotationMatrix(); return true;
  };
  Eigen::Isometry3d a,b;
  if(!objectPose(expected.pose,a) || !objectPose(actual.pose,b)) return false;
  for(std::size_t i=0;i<expected.primitives.size();++i) {
    const auto& x=expected.primitives[i]; const auto& y=actual.primitives[i];
    if(x.type!=shape_msgs::msg::SolidPrimitive::SPHERE || y.type!=x.type ||
       x.dimensions.size()!=1 || y.dimensions.size()!=1 ||
       !std::isfinite(x.dimensions[0]) || !std::isfinite(y.dimensions[0]) ||
       x.dimensions[0]<=0 || std::abs(x.dimensions[0]-y.dimensions[0])>1e-6) return false;
    const auto& p=expected.primitive_poses[i].position; const auto& q=actual.primitive_poses[i].position;
    const Eigen::Vector3d pa=a*Eigen::Vector3d(p.x,p.y,p.z), pb=b*Eigen::Vector3d(q.x,q.y,q.z);
    if(!pa.allFinite() || !pb.allFinite() || (pa-pb).norm()>1e-6) return false;
  }
  return true;
}

class ProfileSceneUpdate {
public:
  using Clock=std::chrono::steady_clock;
  using Cancel=std::function<bool()>;
  struct Policy {
    int attempts=3;
    std::chrono::milliseconds reply_timeout{3000};
  };
  struct Result {
    bool confirmed=false;
    int attempts=0;
    std::string reason;
  };

  explicit ProfileSceneUpdate(rclcpp::Node& owner)
      : receiver_(owner,"_profile_scene_replies"), logger_(owner.get_logger()),
        owner_context_(owner.get_node_base_interface()->get_context()) {
    apply_=receiver_.node().create_client<Apply>(
        owner.get_node_topics_interface()->resolve_topic_name("/apply_planning_scene"));
    get_=receiver_.node().create_client<Get>(
        owner.get_node_topics_interface()->resolve_topic_name("/get_planning_scene"));
    receiver_.start();
  }
  ~ProfileSceneUpdate() { receiver_.stop(); }

  Result apply(const moveit_msgs::msg::CollisionObject& object, const Policy& policy,
               const Cancel& canceled) {
    if(policy.attempts<1 || policy.reply_timeout.count()<=0)
      throw std::invalid_argument("Invalid profile scene retry policy");
    Result result;
    auto request=std::make_shared<Apply::Request>();
    request->scene.is_diff=true; request->scene.robot_state.is_diff=true;
    request->scene.world.collision_objects={object};
    // Every retry is the identical ADD replacement, never an append or a new fit.
    for(int attempt=1;attempt<=policy.attempts && !stopped(canceled);++attempt) {
      result.attempts=attempt;
      RCLCPP_INFO(logger_,"[PROFILE SCENE] stage=apply_begin attempt=%d/%d id=%s spheres=%zu timeout_ms=%lld isolated_context=1",
          attempt,policy.attempts,object.id.c_str(),object.primitives.size(),
          static_cast<long long>(policy.reply_timeout.count()));
      auto reply=rpc<Apply>(apply_,request,policy.reply_timeout,canceled,result.reason);
      if(stopped(canceled)) {result.reason="canceled";return result;}
      if(reply && reply->success) {
        result.confirmed=true;result.reason="apply_reply";
      } else {
        if(reply) result.reason="apply_rejected";
        RCLCPP_WARN(logger_,"[PROFILE SCENE] stage=verify_after_apply attempt=%d predicate=%s; checking exact geometry before retry",
            attempt,result.reason.c_str());
        auto query=std::make_shared<Get::Request>();
        query->components.components=query->components.WORLD_OBJECT_GEOMETRY;
        std::string read_reason;
        auto snapshot=rpc<Get>(get_,query,policy.reply_timeout,canceled,read_reason);
        if(stopped(canceled)) {result.reason="canceled";return result;}
        if(snapshot) {
          for(const auto& found:snapshot->scene.world.collision_objects)
            if(sameInspectionSpheres(object,found)) {
              result.confirmed=true;result.reason="exact_scene_readback";break;
            }
          if(!result.confirmed) result.reason+="; readback_geometry_missing_or_different";
        } else result.reason+="; readback_"+read_reason;
      }
      if(result.confirmed) {
        RCLCPP_INFO(logger_,"[PROFILE SCENE] stage=confirmed attempt=%d source=%s",attempt,result.reason.c_str());
        return result;
      }
      RCLCPP_WARN(logger_,"[PROFILE SCENE] stage=%s attempt=%d/%d predicate=%s retained_fit=1 motion_started=0",
          attempt<policy.attempts?"retry":"retry_exhausted",attempt,policy.attempts,result.reason.c_str());
    }
    if(stopped(canceled)) result.reason="canceled";
    return result;
  }

private:
  using Apply=moveit_msgs::srv::ApplyPlanningScene;
  using Get=moveit_msgs::srv::GetPlanningScene;
  bool stopped(const Cancel& canceled) const {
    return !rclcpp::ok(owner_context_) || (canceled && canceled());
  }
  template<class Service>
  typename Service::Response::SharedPtr rpc(
      const typename rclcpp::Client<Service>::SharedPtr& client,
      const typename Service::Request::SharedPtr& request,
      std::chrono::milliseconds timeout, const Cancel& canceled, std::string& reason) {
    using namespace std::chrono_literals;
    const auto started=Clock::now(), deadline=started+timeout;
    while(!stopped(canceled) && Clock::now()<deadline && !client->service_is_ready())
      client->wait_for_service(20ms);
    if(stopped(canceled)) {reason="canceled";return {};}
    if(!client->service_is_ready()) {reason="service_unavailable";return {};}
    try {
      auto future=client->async_send_request(request);
      // remove_pending_request does not cancel the remote operation. The caller
      // verifies it, or retries the exact same idempotent object replacement.
      struct Cleanup {
        typename rclcpp::Client<Service>::SharedPtr client; int64_t id;
        ~Cleanup(){client->remove_pending_request(id);}
      } cleanup{client,future.request_id};
      RCLCPP_INFO(logger_,"[PROFILE SCENE RPC] service=%s stage=sent request=%lld send_ms=%.1f",
          client->get_service_name(),static_cast<long long>(future.request_id),
          std::chrono::duration<double,std::milli>(Clock::now()-started).count());
      while(!stopped(canceled) && Clock::now()<deadline) {
        if(future.wait_for(20ms)==std::future_status::ready) {
          auto response=future.get();reason="reply";
          RCLCPP_INFO(logger_,"[PROFILE SCENE RPC] service=%s stage=reply elapsed_ms=%.1f",
              client->get_service_name(),std::chrono::duration<double,std::milli>(Clock::now()-started).count());
          return response;
        }
      }
      reason=stopped(canceled)?"canceled":"reply_timeout";
    } catch(const std::exception& error) { reason=std::string("rpc_exception:")+error.what(); }
    return {};
  }
  hb_robot::IsolatedCallbackNode receiver_;
  rclcpp::Logger logger_;
  rclcpp::Context::SharedPtr owner_context_;
  rclcpp::Client<Apply>::SharedPtr apply_;
  rclcpp::Client<Get>::SharedPtr get_;
};
} // namespace hb_robot_skills
