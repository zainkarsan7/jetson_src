#pragma once
#include <rclcpp/rclcpp.hpp>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>

namespace hb_robot_skills {
// Diagnostic delivery must never hold up acquisition, inference or motion
// supervision. A slow subscriber retains at most one pending snapshot per topic.
class InspectionOutputQueue {
 public:
  explicit InspectionOutputQueue(rclcpp::Logger logger) : logger_(logger), worker_([this]{run();}) {}
  ~InspectionOutputQueue() {
    {std::lock_guard<std::mutex> lock(mutex_); stopping_=true; jobs_.clear();}
    cv_.notify_all(); worker_.join();
  }
  void post(std::string topic, std::function<void()> job) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(stopping_) return;
    for(auto& old:jobs_) if(old.first==topic) {old.second=std::move(job);return;}
    if(jobs_.size()>=32) jobs_.pop_front();
    jobs_.emplace_back(std::move(topic),std::move(job));cv_.notify_one();
  }
 private:
  void run() {
    for(;;) {
      std::function<void()> job;
      {std::unique_lock<std::mutex> lock(mutex_);cv_.wait(lock,[this]{return stopping_||!jobs_.empty();});
       if(stopping_) return;
       job=std::move(jobs_.front().second);jobs_.pop_front();}
      try {job();} catch(const std::exception& e) {RCLCPP_WARN(logger_,"[KERF OUTPUT] %s",e.what());}
    }
  }
  rclcpp::Logger logger_;
  std::mutex mutex_;std::condition_variable cv_;
  std::deque<std::pair<std::string,std::function<void()>>> jobs_;
  bool stopping_=false;std::thread worker_;
};
}
