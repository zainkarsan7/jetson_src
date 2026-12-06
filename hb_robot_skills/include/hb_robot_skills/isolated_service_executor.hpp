#pragma once
#include "hb_robot_interfaces/isolated_callback_node.hpp"
#include <cstring>
#include <stdexcept>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace hb_robot_skills {
// Small service replies only: no perception, publishers, blocking callbacks or
// action traffic on this participant. Parent executor progress is not required.
class IsolatedServiceExecutor {
public:
  explicit IsolatedServiceExecutor(rclcpp::Node& owner, int priority=10)
      : receiver_(owner,"_height_service_replies") {
    if(priority<0 || priority>40) throw std::invalid_argument("height.reply_priority must be 0..40");
    receiver_.start([priority,logger=owner.get_logger()] {
#ifdef __linux__
      pthread_setname_np(pthread_self(),"height_replies");
      sched_param requested{};requested.sched_priority=priority;
      const int error=priority?pthread_setschedparam(pthread_self(),SCHED_FIFO,&requested):0;
      int policy=0;sched_param actual{};pthread_getschedparam(pthread_self(),&policy,&actual);
      if(error) RCLCPP_ERROR(logger,"[HEIGHT REPLY EXECUTOR] priority_applied=0 error='%s'",std::strerror(error));
      RCLCPP_INFO(logger,"[HEIGHT REPLY EXECUTOR] isolated_context=1 policy=%d priority=%d requested_fifo=%d qos=unchanged deadlines=unchanged",
                  policy,actual.sched_priority,priority);
#else
      RCLCPP_WARN(logger,"[HEIGHT REPLY EXECUTOR] isolated_context=1 realtime priority unavailable");
#endif
    });
  }
  rclcpp::Node& node(){return receiver_.node();}
  void stop(){receiver_.stop();}
private:
  hb_robot::IsolatedCallbackNode receiver_;
};
}
