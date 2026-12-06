#pragma once
#include <hb_robot_interfaces/msg/kerf_process_history.hpp>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

namespace hb_robot_skills {
// Passive, bounded recording; never waits for ROS services or drives hardware.
// Stop wakes immediately. Exceptions only invalidate diagnostic samples.
class KerfProcessRecorder {
public:
  using Sample=hb_robot_interfaces::msg::KerfProcessSample;
  using History=hb_robot_interfaces::msg::KerfProcessHistory;
  KerfProcessRecorder(History history,std::function<Sample()> sample)
      :history_(std::move(history)),sample_(std::move(sample)) {}
  ~KerfProcessRecorder(){stop();}
  void markDispatched() noexcept { history_.arm_cut_requested=true; }
  void start() noexcept {
    try {
      worker_=std::thread([this] {
        while(true) {
          {std::lock_guard<std::mutex> lock(mutex_);if(stopped_) break;}
          try {
            if(history_.samples.size()<2400) history_.samples.push_back(sample_());
            else history_.truncated=true;
          } catch(...) {history_.truncated=true;}
          std::unique_lock<std::mutex> lock(mutex_);
          if(cv_.wait_for(lock,std::chrono::milliseconds(100),[&]{return stopped_;})) break;
        }
      });
    } catch(...) {history_.truncated=true;}
  }
  void requestStop() noexcept {
    {std::lock_guard<std::mutex> lock(mutex_);stopped_=true;}cv_.notify_all();
  }
  void stop() noexcept {
    requestStop();
    if(worker_.joinable()) worker_.join();
  }
  const History& finish(bool attempt_finished=false,bool motion_finished=false){
    stop();history_.attempt_finished=attempt_finished;history_.motion_finished=motion_finished;return history_;
  }
private:
  History history_;std::function<Sample()> sample_;
  std::thread worker_;std::mutex mutex_;std::condition_variable cv_;bool stopped_=false;
};
} // namespace hb_robot_skills
