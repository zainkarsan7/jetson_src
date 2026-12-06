#pragma once
#include "hb_robot_interfaces/isolated_callback_node.hpp"
#include "hb_robot_skills/service_reply_timing.hpp"
#include <ur_msgs/srv/set_io.hpp>
#include <mutex>
#include <cstring>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace hb_robot_skills {
// Only SetIO response callbacks run here. No publishers, perception, action
// callbacks, waits, or hardware commands run on the high-priority thread.
class TorchIOChannel {
public:
  using Client = rclcpp::Client<ur_msgs::srv::SetIO>;
  struct Request {
    Client::SharedFuture future;
    std::shared_ptr<ServiceReplyTiming> timing = std::make_shared<ServiceReplyTiming>();
    int64_t id = -1;
  };
  TorchIOChannel(rclcpp::Node& owner, const std::string& service, int priority)
      : receiver_(owner,"_torch_io_reply"), logger_(owner.get_logger()) {
    if(priority<0 || priority>40)
      throw std::invalid_argument("torch_io_reply_priority must be 0..40, below the UR control loop priority 50");
    client=receiver_.node().create_client<ur_msgs::srv::SetIO>(service,rmw_qos_profile_services_default);
    receiver_.start([priority,logger=logger_] {
#ifdef __linux__
      pthread_setname_np(pthread_self(),"torch_io_reply");
      sched_param requested{};requested.sched_priority=priority;
      const int error=priority?pthread_setschedparam(pthread_self(),SCHED_FIFO,&requested):0;
      int policy=0;sched_param actual{};pthread_getschedparam(pthread_self(),&policy,&actual);
      if(error) RCLCPP_ERROR(logger,"[TORCH IO EXECUTOR] isolated_context=1 requested_fifo=%d priority_applied=0 error='%s'; response deadlines unchanged",
                            priority,std::strerror(error));
      RCLCPP_INFO(logger,"[TORCH IO EXECUTOR] isolated_context=1 policy=%d priority=%d requested_fifo=%d qos=unchanged",
                  policy,actual.sched_priority,priority);
#else
      RCLCPP_WARN(logger,"[TORCH IO EXECUTOR] isolated_context=1 realtime priority unavailable on this platform");
#endif
    });
  }
  ~TorchIOChannel() { receiver_.stop(); }
  Client::SharedPtr client;
  bool hasUnconfirmedOff() {
    std::lock_guard<std::mutex> lock(mutex_);
    return off_&&!confirmed(off_);
  }
  // Coalesce containment's simultaneous OFF requests with its blocking OFF
  // handshake. Do not let a burst queue behind one another at the controller.
  std::shared_ptr<Request> send(int pin,bool on,std::chrono::milliseconds lifetime,bool& reused) {
    std::lock_guard<std::mutex> lock(mutex_);reused=false;
    if(on&&off_&&!confirmed(off_)) return {}; // No ON after an outstanding or rejected OFF.
    if(off_ && off_->future.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready) {
      if(Steady::now()<off_deadline_) {reused=true;return off_;}
      client->remove_pending_request(off_->id);off_.reset();
    }
    auto out=std::make_shared<Request>();
    auto request=std::make_shared<ur_msgs::srv::SetIO::Request>();
    request->fun=1;request->pin=pin;request->state=on?1.:0.;
    const auto timing=out->timing;
    auto pending=client->async_send_request(request,[timing](Client::SharedFuture) {timing->received();});
    out->future=pending.future;out->id=pending.request_id;timing->request_id.store(out->id);
    if(!on) {off_=out;off_deadline_=Steady::now()+lifetime;}
    else off_.reset();
    return out;
  }
  void abandon(const std::shared_ptr<Request>& request) {
    std::lock_guard<std::mutex> lock(mutex_);
    client->remove_pending_request(request->id);
    if(off_==request) off_.reset();
  }
private:
  static bool confirmed(const std::shared_ptr<Request>& request) {
    if(request->future.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready) return false;
    try {const auto response=request->future.get();return response&&response->success;}
    catch(const std::exception&) {return false;}
  }
  using Steady=std::chrono::steady_clock;
  hb_robot::IsolatedCallbackNode receiver_;
  rclcpp::Logger logger_;
  std::mutex mutex_;
  std::shared_ptr<Request> off_;
  Steady::time_point off_deadline_;
};
} // namespace hb_robot_skills
