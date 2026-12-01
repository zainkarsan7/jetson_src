#pragma once
#include "hb_robot_awp/imu_settling.hpp"
#include "hb_robot_awp/configuration_snapshot.hpp"
#include <hb_robot_awp/msg/imu_settling.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <iomanip>
#include <memory>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <type_traits>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <hb_robot_interfaces/srv/approve_motion.hpp>
#include <hb_robot_interfaces/msg/task_state.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit/robot_state/conversions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using MGI = moveit::planning_interface::MoveGroupInterface;
using TaskState = hb_robot_interfaces::msg::TaskState;
using Approval = hb_robot_interfaces::srv::ApproveMotion;

class AwpExcitationServer final : public rclcpp::Node {
public:
  explicit AwpExcitationServer(bool cutting = false) : Node(cutting ? "cut_pose_experiment" : "awp_excitation_server"), cutting_(cutting) {
    group_ = declare_parameter<std::string>("planning_group", "manipulator");
    home_ = declare_parameter<std::string>("home_named_target", cutting ? "inspection_home" : "excitation_home");
    nominal_targets_ = declare_parameter<std::vector<std::string>>("nominal_targets", cutting ? std::vector<std::string>{"cut_forward","cut_down","cut_up"} : std::vector<std::string>{"excitation_home"});
    joint_names_ = declare_parameter<std::vector<std::string>>("excited_joints", std::vector<std::string>{});
    delta_ = declare_parameter<double>("joint_delta_rad", 0.035);
    rcl_interfaces::msg::ParameterDescriptor campaign_parameters;
    campaign_parameters.read_only=true; // A campaign is planned with startup settings.
    scales_ = declare_parameter<std::vector<double>>("velocity_scales", {0.05, 0.10}, campaign_parameters);
    const double acceleration = declare_parameter<double>("acceleration_scale", 0.05, campaign_parameters);
    accel_scales_ = accelerationScales(declare_parameter<std::vector<double>>(
        "acceleration_scales", std::vector<double>{}, campaign_parameters), acceleration);
    repetitions_ = declare_parameter<int>("repetitions", 1, campaign_parameters);
    min_observation_ = declare_parameter<double>("min_observation_s", 4.0);
    settle_timeout_ = declare_parameter<double>("settle_timeout_s", 15.0);
    settle_hold_ = declare_parameter<double>("settle_hold_s", 0.8);
    settle_window_ = declare_parameter<double>("settle_window_s", 0.5);
    accel_rms_limit_ = declare_parameter<double>("settle_accel_rms_m_s2", 0.20);
    gyro_rms_limit_ = declare_parameter<double>("settle_gyro_rms_rad_s", 0.025);
    max_sample_age_ = declare_parameter<double>("max_imu_age_s", 0.3);
    start_tolerance_ = declare_parameter<double>("start_joint_tolerance_rad", 0.02);
    planning_time_ = declare_parameter<double>("planning_time_s", 8.0);
    execute_motion_ = declare_parameter<bool>("execute_motion", false);
    require_approval_ = declare_parameter<bool>("require_motion_approval", true);
    const auto uni_topic = declare_parameter<std::string>("imu_1_topic", "/mpu6050/imu");
    const auto mpu_topic = declare_parameter<std::string>("imu_2_topic", "/mpu6050_2/imu");
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only=true; // Configure before startup; avoid successful but ineffective runtime sets.
    configuration_enabled_=declare_parameter<bool>("configuration_snapshot_enabled", false, fixed);
    configuration_reference_=declare_parameter<std::string>("configuration_reference_frame", "innomaker_aruco_105", fixed);
    configuration_platform_=declare_parameter<std::string>("configuration_platform_frame", "innomaker_aruco_110", fixed);
    configuration_samples_=declare_parameter<int>("configuration_samples", 10, fixed);
    configuration_timeout_=declare_parameter<double>("configuration_timeout_s", 3.0, fixed);
    configuration_max_age_=declare_parameter<double>("configuration_max_age_s", 0.5, fixed);
    if(configuration_samples_<1 || configuration_samples_>100 ||
       !std::isfinite(configuration_timeout_) || configuration_timeout_<=0 || configuration_timeout_>30 ||
       !std::isfinite(configuration_max_age_) || configuration_max_age_<=0 || configuration_max_age_>5 ||
       (configuration_enabled_ && (configuration_reference_.empty() || configuration_platform_.empty() ||
        configuration_reference_==configuration_platform_)))
      throw std::invalid_argument("Invalid AWP configuration snapshot parameters");
    configuration_pub_=create_publisher<hb_robot_awp::msg::AwpConfiguration>(
        "~/configuration",rclcpp::QoS(1).reliable().transient_local());
    imu_dropout_grace_=declare_parameter<double>("imu_dropout_grace_s", 1.0, fixed);
    if(!std::isfinite(imu_dropout_grace_) || imu_dropout_grace_<0 || imu_dropout_grace_>10)
      throw std::invalid_argument("imu_dropout_grace_s must be between 0 and 10 seconds");
    k4a_enabled_=declare_parameter<bool>("k4a_enabled", true, fixed);
    k4a_required_=declare_parameter<bool>("k4a_required_for_settling", true, fixed);
    const auto k4a_topic=declare_parameter<std::string>("k4a_imu_topic", "/k4a/imu", fixed);
    k4a_policy_.max_age_s=declare_parameter<double>("k4a_max_sample_age_s", 0.5, fixed);
    k4a_policy_.max_future_stamp_s=declare_parameter<double>("k4a_max_future_stamp_s", 0.030, fixed);
    k4a_policy_.window_s=declare_parameter<double>("k4a_settle_window_s", 1.0, fixed);
    k4a_policy_.min_rate_hz=declare_parameter<double>("k4a_min_rate_hz", 30.0, fixed);
    k4a_policy_.accel_rms_limit=declare_parameter<double>("k4a_settle_accel_rms_m_s2", 0.20, fixed);
    k4a_policy_.gyro_rms_limit=declare_parameter<double>("k4a_settle_gyro_rms_rad_s", 0.025, fixed);
    for (const double v:{k4a_policy_.max_age_s,k4a_policy_.window_s,k4a_policy_.min_rate_hz,
                         k4a_policy_.accel_rms_limit,k4a_policy_.gyro_rms_limit,k4a_policy_.max_future_stamp_s})
      if(!std::isfinite(v)) throw std::invalid_argument("Non-finite K4A settling parameter");
    if(k4a_policy_.max_age_s<=0 || k4a_policy_.max_age_s>10 ||
       k4a_policy_.window_s<=0 || k4a_policy_.window_s>10 ||
       k4a_policy_.min_rate_hz<0 || k4a_policy_.min_rate_hz>1000 ||
       k4a_policy_.accel_rms_limit<=0 || k4a_policy_.gyro_rms_limit<=0 ||
       k4a_policy_.max_future_stamp_s<0 || k4a_policy_.max_future_stamp_s>0.1 ||
       (k4a_enabled_ && k4a_topic.empty())) throw std::invalid_argument("Invalid K4A settling parameters");
    imu_topics_={uni_topic,mpu_topic,k4a_topic};
    for (const double v : {delta_, min_observation_, settle_timeout_, settle_hold_,
         settle_window_, accel_rms_limit_, gyro_rms_limit_, max_sample_age_, start_tolerance_, planning_time_})
      if (!std::isfinite(v)) throw std::invalid_argument("Non-finite experiment parameter");
    if (nominal_targets_.empty() || joint_names_.size() > 6 || !(delta_ > 0 && delta_ <= delta_max_) ||
        repetitions_ < 1 || repetitions_ > 5 || scales_.empty() ||
        !std::all_of(scales_.begin(), scales_.end(), [](double v){return std::isfinite(v) && v > 0 && v <= 0.5;}) ||
        min_observation_ < 0 ||
        settle_timeout_ < min_observation_ || settle_hold_ <= 0 || settle_window_ <= 0 ||
        accel_rms_limit_ <= 0 || gyro_rms_limit_ <= 0 || max_sample_age_ <= 0 ||
        start_tolerance_ <= 0 || planning_time_ <= 0) {
      throw std::invalid_argument("Invalid excitation parameters");
    }
    events_ = create_publisher<std_msgs::msg::String>("~/events", rclcpp::QoS(100).reliable());
    display_ = create_publisher<moveit_msgs::msg::DisplayTrajectory>(
        "~/display_planned_path", rclcpp::QoS(1).reliable().transient_local());
    preview_callbacks_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    preview_service_=create_service<std_srvs::srv::Trigger>("~/preview_campaign",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response) {
        std::shared_ptr<const moveit_msgs::msg::DisplayTrajectory> preview;
        std::string details;
        {std::lock_guard<std::mutex> lock(preview_mutex_);preview=campaign_preview_;details=campaign_preview_details_;}
        if(!preview) {response->success=false;response->message="No complete campaign preview; plan a campaign first";return;}
        display_->publish(*preview);
        event("CAMPAIGN_PREVIEW_REPUBLISHED",details);
        response->success=true;response->message="Published cached full campaign on "+std::string(display_->get_topic_name());
      },rmw_qos_profile_services_default,preview_callbacks_);
    auto qos = rclcpp::SensorDataQoS();
    uni_sub_ = create_subscription<sensor_msgs::msg::Imu>(uni_topic, qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m){addImu(0, *m);});
    mpu_sub_ = create_subscription<sensor_msgs::msg::Imu>(mpu_topic, qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m){addImu(1, *m);});
    if(k4a_enabled_) k4a_sub_=create_subscription<sensor_msgs::msg::Imu>(k4a_topic,qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m){addImu(2,*m);});
    imu_metrics_=create_publisher<hb_robot_awp::msg::ImuSettling>("~/imu_settling",rclcpp::QoS(10).best_effort());
    metrics_timer_=create_wall_timer(1s,[this]{publishImuMetrics();});
    RCLCPP_INFO(get_logger(),"[EXPERIMENT K4A] topic=%s enabled=%d required=%d min_rate_hz=%.1f max_age_s=%.3f window_s=%.2f future_tolerance_s=%.3f",
      k4a_topic.c_str(),k4a_enabled_,k4a_enabled_ && k4a_required_,k4a_policy_.min_rate_hz,
      k4a_policy_.max_age_s,k4a_policy_.window_s,k4a_policy_.max_future_stamp_s);
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>("/joint_states", qos,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m){
        std::lock_guard<std::mutex> l(mutex_); joint_received_ = Clock::now();
        joint_state_ = *m;
      });
    motion_fault_sub_ = create_subscription<std_msgs::msg::Bool>("/motion_fault", rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr m){if(m->data) fault("/motion_fault");});
    task_sub_ = create_subscription<TaskState>("/task_state", rclcpp::QoS(1).reliable().transient_local(),
      [this](TaskState::ConstSharedPtr m){
        if (m->motion_fault_active || m->process_fault_active) fault("TaskState fault");
      });
    approval_service_ = create_service<Approval>("~/approve_motion",
      [this](const Approval::Request::SharedPtr req, Approval::Response::SharedPtr resp){
        std::unique_lock<std::mutex> l(mutex_);
        if (!approval_pending_) {
          resp->accepted = false; setApprovalMessage(*resp, false, "No pending trial approval"); return;
        }
        if(req->approve && (joint_received_==Clock::time_point{} || Clock::now()-joint_received_>=500ms)) {
          resp->accepted=false;
          setApprovalMessage(*resp,false,"Waiting for fresh joint feedback; plan approval remains pending");
          l.unlock();
          event("APPROVAL_FEEDBACK_WAIT","plan_retained=1 joint_limit_ms=500");
          return;
        }
        approved_ = req->approve; rejected_ = !req->approve;
        resp->accepted = true;
        setApprovalMessage(*resp, req->approve, req->approve ? "Approved pending step" : "Rejected pending step");
        cv_.notify_all();
      });
    start_service_ = create_service<std_srvs::srv::Trigger>("~/start",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr resp){
        if (!initialized_.load()) {resp->success=false;resp->message="Not initialized";return;}
        if (fault_latched_.load()) {resp->success=false;resp->message="Fault latched; restart node after diagnosis";return;}
        bool expected=false;
        if (!busy_.compare_exchange_strong(expected,true)) {
          resp->success=false;resp->message="Campaign already active";return;
        }
        if (worker_.joinable()) worker_.join();
        {std::lock_guard<std::mutex> lock(preview_mutex_);campaign_preview_.reset();campaign_preview_details_.clear();}
        stop_.store(false);
        imu_dropout_reported_=false;
        approval_feedback_reported_=false;
        worker_=std::thread([this]{run();busy_.store(false);});
        resp->success=true;resp->message="Computing complete campaign; one combined approval if enabled";
      });
    watchdog_ = create_wall_timer(100ms,[this]{
      if (busy_.load() && execute_motion_) {
        std::string why;
        const bool fresh=imuFresh(&why);
        if(!fresh && !imu_dropout_reported_) {
          event("IMU_DROPOUT", "uncertain=1 "+why);
          imu_dropout_reported_=true;
        } else if(fresh && imu_dropout_reported_) {
          event("IMU_RESTORED", "data_fresh=1 previous_interval_uncertain=1");
          imu_dropout_reported_=false;
        }
        if(!imuWithinDropoutGrace()) requestStop("IMU dropout grace exceeded: "+why);
        const double joint_age_ms=jointFeedbackAgeMs();
        const bool joint_fresh=joint_age_ms>=0 && joint_age_ms<500;
        if(!joint_fresh && motion_active_.load())
          requestStop("Joint feedback stale during motion: age_ms="+std::to_string(joint_age_ms)+" limit_ms=500");
        bool approval_pending;
        {std::lock_guard<std::mutex> l(mutex_);approval_pending=approval_pending_;}
        if(!joint_fresh && approval_pending && !approval_feedback_reported_) {
          event("APPROVAL_FEEDBACK_WAIT","plan_retained=1 age_ms="+std::to_string(joint_age_ms)+" limit_ms=500");
          approval_feedback_reported_=true;
        } else if(joint_fresh && approval_feedback_reported_) {
          event("JOINT_FEEDBACK_RESTORED","approval_can_proceed=1");
          approval_feedback_reported_=false;
        }
      }
    });
    stop_service_ = create_service<std_srvs::srv::Trigger>("~/stop",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr resp){
        requestStop("Operator stop");resp->success=true;resp->message="Stop requested";
      });
  }

  void initialize() {
    move_group_ = std::make_shared<MGI>(shared_from_this(), group_);
    move_group_->setPlanningTime(planning_time_);
    const auto * jmg = move_group_->getRobotModel()->getJointModelGroup(group_);
    if (!jmg) throw std::runtime_error("Unknown MoveIt group " + group_);
    const auto variables = jmg->getVariableNames();
    if (joint_names_.empty()) joint_names_ = variables;
    if (variables.size() != 6) throw std::runtime_error("Expected a six-joint UR planning group");
    auto unique_names=joint_names_;
    std::sort(unique_names.begin(),unique_names.end());
    if (std::adjacent_find(unique_names.begin(),unique_names.end()) != unique_names.end())
      throw std::runtime_error("Duplicate excited joint name");
    for (const auto & n : joint_names_) {
      if (std::find(variables.begin(), variables.end(), n) == variables.end())
        throw std::runtime_error("Joint not in planning group: " + n);
    }
    {
      auto required=nominal_targets_; required.push_back(home_);
      for (const auto & target : required) {
        const auto names=move_group_->getNamedTargets();
        if (std::find(names.begin(), names.end(), target)==names.end())
          throw std::runtime_error("SRDF named target missing: " + target);
      }
    }
    initialized_.store(true);
    RCLCPP_INFO(get_logger(), "[EXPERIMENT FRAMES] MoveIt planning_frame=%s group=%s; named joint targets use the URDF wall mount",
      move_group_->getPlanningFrame().c_str(), group_.c_str());
    RCLCPP_WARN(get_logger(), "Excitation node initialized: execute_motion=%d campaign_approval=%d; torch MUST remain disabled", execute_motion_, require_approval_);
  }

  ~AwpExcitationServer() override {
    stop_.store(true); cv_.notify_all();
    if (busy_.load() && initialized_.load()) {try {move_group_->stop();} catch (...) {}}
    if (worker_.joinable()) worker_.join();
  }

private:
  friend class ExperimentFeedbackTest;
  struct MotionExecutionScope {
    std::atomic<bool>& active;
    explicit MotionExecutionScope(std::atomic<bool>& flag):active(flag) {active.store(true);}
    ~MotionExecutionScope() {active.store(false);}
    MotionExecutionScope(const MotionExecutionScope&)=delete;
    MotionExecutionScope& operator=(const MotionExecutionScope&)=delete;
  };
  template<class Response> static void setApprovalMessage(Response& r, bool ok, const std::string& text) {
    if constexpr (std::is_assignable_v<decltype(r.message)&, std::string>) r.message=text;
    else r.message=ok;
  }
  struct ImuChannel {
    std::deque<awp_excitation::ImuSample> samples;
    int64_t stamp_ns=0;
    uint64_t accepted=0,rejected=0;
    std::array<uint64_t,static_cast<size_t>(awp_excitation::ImuSampleRejection::COUNT)> reject_counts{};
    std::string frame;
  };
  awp_excitation::SettlingPolicy imuPolicy(size_t i) const {
    return i==2 ? k4a_policy_ : awp_excitation::SettlingPolicy{
      max_sample_age_,settle_window_,0,accel_rms_limit_,gyro_rms_limit_};
  }
  bool requiredImu(size_t i) const { return i<2 || (k4a_enabled_ && k4a_required_); }
  void addImu(size_t i, const sensor_msgs::msg::Imu & m) {
    using Reject=awp_excitation::ImuSampleRejection;
    const auto reject=[&](Reject reason) {
      std::lock_guard<std::mutex> l(mutex_);
      ++imu_[i].rejected;++imu_[i].reject_counts[static_cast<size_t>(reason)];
    };
    if (m.header.stamp.sec<0 || m.header.stamp.nanosec>=1000000000u ||
        m.angular_velocity_covariance[0]<0 || m.linear_acceleration_covariance[0]<0) {reject(Reject::MALFORMED);return;}
    const auto stamp=rclcpp::Time(m.header.stamp);
    const double age=(now()-stamp).seconds();
    const auto policy=imuPolicy(i);
    const auto age_rejection=awp_excitation::sampleAgeRejection(age,policy);
    if(age_rejection!=Reject::NONE) {reject(age_rejection);return;}
    const auto & a=m.linear_acceleration; const auto & g=m.angular_velocity;
    const std::array<double,6> values={a.x,a.y,a.z,g.x,g.y,g.z};
    if(!std::all_of(values.begin(),values.end(),[](double x){return std::isfinite(x);})) {reject(Reject::MALFORMED);return;}
    // Bounded device timestamp lead is tolerated without dating a sample in
    // the future. Stale source stamps still age the sample; raw stamps remain
    // strictly increasing and are retained in the published metrics.
    const auto measured=Clock::now()-std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(std::max(0.0,age)));
    std::lock_guard<std::mutex> l(mutex_);
    auto& channel=imu_[i];auto& q=channel.samples;
    if(!q.empty() && (stamp.nanoseconds()<=channel.stamp_ns || measured<=q.back().measured)) {
      ++channel.rejected;++channel.reject_counts[static_cast<size_t>(Reject::OUT_OF_ORDER)];return;
    }
    channel.stamp_ns=stamp.nanoseconds();channel.frame=m.header.frame_id;
    ++channel.accepted;
    q.push_back({measured,values});
    const auto retention=std::chrono::duration<double>(policy.window_s+policy.max_age_s+0.1);
    while(q.size()>1000 || (!q.empty() && measured-q.front().measured>retention)) q.pop_front();
  }
  void publishImuMetrics() {
    std::vector<hb_robot_awp::msg::ImuSettling> messages;
    {
      std::lock_guard<std::mutex> l(mutex_);
      const auto tick=Clock::now();
      for(size_t i=0;i<(k4a_enabled_?3u:2u);++i) {
        const auto policy=imuPolicy(i);
        const auto result=awp_excitation::evaluateSettling(imu_[i].samples,policy,tick);
        hb_robot_awp::msg::ImuSettling m;
        m.header.stamp=now();m.sensor=i==0?"base_imu_1":i==1?"base_imu_2":"tool_k4a";
        m.topic=imu_topics_[i];m.sensor_frame=imu_[i].frame;m.sample_stamp_ns=imu_[i].stamp_ns;
        m.required=requiredImu(i);m.fresh=result.fresh;m.settled=result.settled;
        m.sample_count=result.count;m.rejected_samples=imu_[i].rejected;
        m.sample_age_s=result.age_s;m.window_span_s=result.span_s;m.measured_rate_hz=result.rate_hz;
        m.max_gap_s=result.max_gap_s;m.accel_residual_rms_m_s2=result.accel_rms;
        m.gyro_residual_rms_rad_s=result.gyro_rms;m.reason=result.reason;
        m.max_age_s=policy.max_age_s;m.min_rate_hz=policy.min_rate_hz;
        m.accel_rms_limit_m_s2=policy.accel_rms_limit;m.gyro_rms_limit_rad_s=policy.gyro_rms_limit;
        messages.push_back(std::move(m));
      }
    }
    for(const auto& m:messages) imu_metrics_->publish(m);
  }
  void event(const std::string & kind, const std::string & details="") {
    std_msgs::msg::String m;
    std::ostringstream os;
    os<<"stamp_ns="<<now().nanoseconds()<<" event="<<kind<<" "<<details;
    m.data=os.str();events_->publish(m);
    RCLCPP_INFO(get_logger(), "%s", m.data.c_str());
  }
  void requestStop(const std::string & why) {
    const bool first=!stop_.exchange(true);
    {std::lock_guard<std::mutex> l(mutex_);cv_.notify_all();}
    if (first) {
      event("STOP_REQUESTED", "reason="+why);
      if (initialized_.load()) move_group_->stop();
    }
  }
  void fault(const std::string & why) {fault_latched_.store(true);requestStop(why);}
  bool alive() const {return rclcpp::ok() && !stop_.load();}
  bool waitSeconds(double seconds) {
    const auto until=Clock::now()+std::chrono::duration<double>(seconds);
    while(alive() && Clock::now()<until) std::this_thread::sleep_for(20ms);
    return alive();
  }
  bool imuFresh(std::string* why=nullptr) {
    std::lock_guard<std::mutex> l(mutex_);
    const auto tick=Clock::now();
    for(size_t i=0;i<imu_.size();++i) if(requiredImu(i)) {
      const auto& q=imu_[i].samples;
      if(q.empty() || std::chrono::duration<double>(tick-q.back().measured).count()>imuPolicy(i).max_age_s) {
        if(why) *why="IMU missing/stale: "+imu_topics_[i]+" limit_s="+std::to_string(imuPolicy(i).max_age_s);
        return false;
      }
    }
    return true;
  }
  bool settled() {
    std::lock_guard<std::mutex> l(mutex_);
    const auto tick=Clock::now();
    for(size_t i=0;i<imu_.size();++i) if(requiredImu(i) &&
        !awp_excitation::evaluateSettling(imu_[i].samples,imuPolicy(i),tick).settled) return false;
    return true;
  }
  void reportSettlingGates(const std::string& label) {
    std::vector<std::string> reports;
    {
      std::lock_guard<std::mutex> l(mutex_);
      const auto tick=Clock::now();
      for(size_t i=0;i<imu_.size();++i) if(requiredImu(i)) {
        const auto policy=imuPolicy(i);
        const auto result=awp_excitation::evaluateSettling(imu_[i].samples,policy,tick);
        const auto& channel=imu_[i];
        const auto count=[&](awp_excitation::ImuSampleRejection reason) {
          return channel.reject_counts[static_cast<size_t>(reason)];
        };
        std::ostringstream os;
        os<<label<<" topic="<<imu_topics_[i]<<" reason="<<result.reason
          <<" fresh="<<result.fresh<<" age_s="<<result.age_s<<" max_age_s="<<policy.max_age_s
          <<" rate_hz="<<result.rate_hz<<" min_rate_hz="<<policy.min_rate_hz
          <<" window_samples="<<result.count<<" span_s="<<result.span_s<<" window_s="<<policy.window_s
          <<" max_gap_s="<<result.max_gap_s
          <<" accel_rms="<<result.accel_rms<<" accel_limit="<<policy.accel_rms_limit
          <<" gyro_rms="<<result.gyro_rms<<" gyro_limit="<<policy.gyro_rms_limit
          <<" accepted="<<channel.accepted<<" rejected="<<channel.rejected
          <<" future_rejected="<<count(awp_excitation::ImuSampleRejection::FUTURE_STAMP)
          <<" future_tolerance_s="<<policy.max_future_stamp_s
          <<" stale_rejected="<<count(awp_excitation::ImuSampleRejection::STALE_STAMP)
          <<" order_rejected="<<count(awp_excitation::ImuSampleRejection::OUT_OF_ORDER)
          <<" malformed_rejected="<<count(awp_excitation::ImuSampleRejection::MALFORMED);
        reports.push_back(os.str());
      }
    }
    // Publish outside the sample lock; diagnostics must not block IMU ingestion.
    for(const auto& report:reports) event("SETTLING_GATE",report);
  }
  bool imuWithinDropoutGrace() {
    std::lock_guard<std::mutex> l(mutex_);
    const auto tick=Clock::now();
    for(size_t i=0;i<imu_.size();++i) if(requiredImu(i) &&
        !awp_excitation::withinDropoutGrace(imu_[i].samples,imuPolicy(i),tick,imu_dropout_grace_))
      return false;
    return true;
  }
  bool waitForFreshImu(const std::string& label) {
    bool waiting=false;
    while(alive()) {
      std::string why;
      if(imuFresh(&why)) {
        if(waiting) event("IMU_WAIT_COMPLETE",label);
        return true;
      }
      if(!imuWithinDropoutGrace()) {event("IMU_UNAVAILABLE",label+" "+why);return false;}
      if(!waiting) {event("IMU_WAIT",label+" uncertain=1 "+why);waiting=true;}
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }
  moveit::core::RobotStatePtr currentStateWithFreshImu(const std::string& label) {
    while(alive() && waitForFreshImu(label) && waitForJointFeedback(label)) {
      auto state=move_group_->getCurrentState(2.0);
      if(!alive() || !state) return {};
      // getCurrentState may itself wait. Recheck the IMUs after that wait,
      // refreshing the robot snapshot as well if another dropout intervened.
      const bool joints_fresh=jointFeedbackFresh();
      if(imuFresh() && joints_fresh) return state;
    }
    return {};
  }
  bool observeAndSettle(const std::string & label) {
    event("SETTLING_START", label);
    const auto started=Clock::now();
    auto deadline=started+std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(settle_timeout_));
    const double recovery_window=std::max(settle_window_,
        k4a_enabled_ && k4a_required_ ? k4a_policy_.window_s : 0.0)+settle_hold_+0.1;
    bool waiting_for_imu=false;
    Clock::time_point stable_since{};
    while(alive()) {
      const double elapsed=std::chrono::duration<double>(Clock::now()-started).count();
      if(!imuFresh()) {
        if(!imuWithinDropoutGrace()) {event("SENSOR_STALE",label+" grace_exceeded=1");return false;}
        if(!waiting_for_imu) event("SETTLING_DATA_GAP",label+" uncertain=1");
        waiting_for_imu=true;stable_since={};
        std::this_thread::sleep_for(40ms);continue;
      }
      if(waiting_for_imu) {
        // A brief dropout near the deadline must still allow a fresh quiet
        // window and the full stable hold, without claiming the gap was quiet.
        deadline=std::max(deadline,Clock::now()+std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(recovery_window)));
        waiting_for_imu=false;
        event("SETTLING_DATA_RESTORED",label+" previous_interval_uncertain=1");
      }
      if(Clock::now()>deadline) {
        const double quiet=stable_since==Clock::time_point{} ? 0.0 :
            std::chrono::duration<double>(Clock::now()-stable_since).count();
        event("SETTLING_TIMEOUT",label+" stable_for_s="+std::to_string(quiet)+
            " hold_required_s="+std::to_string(settle_hold_));
        reportSettlingGates(label);
        return false;
      }
      if(elapsed>=min_observation_ && settled()) {
        if(stable_since==Clock::time_point{}) stable_since=Clock::now();
        if(std::chrono::duration<double>(Clock::now()-stable_since).count()>=settle_hold_) {
          event("SETTLED",label+" elapsed_s="+std::to_string(elapsed));return true;
        }
      } else stable_since={};
      std::this_thread::sleep_for(40ms);
    }
    return false;
  }
  bool approve(const std::string & label) {
    if (!require_approval_ || !execute_motion_) return alive();
    {
      std::lock_guard<std::mutex> l(mutex_);
      approval_pending_=true;approved_=false;rejected_=false;
    }
    event("APPROVAL_REQUIRED",label);
    std::unique_lock<std::mutex> l(mutex_);
    cv_.wait(l,[this]{return approved_||rejected_||stop_.load()||!rclcpp::ok();});
    const bool ok=approved_ && alive();
    approval_pending_=false;approved_=false;rejected_=false;
    l.unlock();
    event(ok?"APPROVED":"APPROVAL_DENIED",label);
    return ok;
  }
  double jointFeedbackAgeMs() {
    std::lock_guard<std::mutex> l(mutex_);
    return joint_received_==Clock::time_point{} ? -1.0 :
        std::chrono::duration<double,std::milli>(Clock::now()-joint_received_).count();
  }
  bool jointFeedbackFresh() {
    const double age_ms=jointFeedbackAgeMs();
    return age_ms>=0 && age_ms<500;
  }
  bool waitForJointFeedback(const std::string& label) {
    bool waiting=false;
    while(alive()) {
      if(jointFeedbackFresh()) {
        if(waiting) event("JOINT_FEEDBACK_RESTORED",label);
        return true;
      }
      if(!waiting) {
        event("JOINT_FEEDBACK_WAIT",label+" no_motion=1 age_ms="+std::to_string(jointFeedbackAgeMs()));
        waiting=true;
      }
      std::this_thread::sleep_for(40ms);
    }
    return false;
  }
  static std::vector<double> accelerationScales(const std::vector<double>& configured, double fallback) {
    const auto values=configured.empty() ? std::vector<double>{fallback} : configured;
    if(!std::all_of(values.begin(),values.end(),[](double v){return std::isfinite(v) && v>0 && v<=0.5;}))
      throw std::invalid_argument("acceleration_scales (or acceleration_scale fallback) must be in (0, 0.5]");
    return values;
  }

  struct CampaignStep {
    std::string label, settle_label, completion_kind, completion_details;
    std::vector<double> target;
    double velocity=0, acceleration=0;
    MGI::Plan plan;
  };

  // Construct every repetition before planning or requesting approval.
  template<class ResolveNamedTarget>
  std::vector<CampaignStep> makeSchedule(
      const std::vector<std::string>& variables, ResolveNamedTarget resolve) const {
    std::vector<CampaignStep> steps;
    const auto add=[&](const std::string& label, const std::vector<double>& q,
                       double speed, double acceleration, const std::string& settle,
                       const std::string& kind="", const std::string& details="") {
      if(q.size()!=variables.size() ||
         !std::all_of(q.begin(),q.end(),[](double v){return std::isfinite(v);}))
        throw std::runtime_error("Invalid campaign target: "+label);
      CampaignStep step;
      step.label=label;step.target=q;step.velocity=speed;step.acceleration=acceleration;step.settle_label=settle;
      step.completion_kind=kind;step.completion_details=details;
      steps.push_back(std::move(step));
    };
    const double entry_speed=*std::min_element(scales_.begin(),scales_.end());
    const double entry_acceleration=*std::min_element(accel_scales_.begin(),accel_scales_.end());
    const auto settings=[](double speed,double acceleration) {
      return " velocity="+std::to_string(speed)+" acceleration="+std::to_string(acceleration);
    };
    if(cutting_) {
      const auto home=resolve(home_);
      const auto entry_label="pose="+home_+settings(entry_speed,entry_acceleration);
      add(entry_label+" phase=initial_home",home,entry_speed,entry_acceleration,
          entry_label+" phase=home_baseline");
      for(const double speed:scales_) for(const double acceleration:accel_scales_)
      for(int repeat=0;repeat<repetitions_;++repeat) for(const auto& name:nominal_targets_) {
        const auto label="pose="+name+" repeat="+std::to_string(repeat)+settings(speed,acceleration);
        add(label+" phase=cut_posture",resolve(name),speed,acceleration,
            label+" phase=measurement","MEASUREMENT_COMPLETE",label);
        const auto home_label="pose="+home_+" repeat="+std::to_string(repeat)+" after="+name+settings(speed,acceleration);
        add(home_label+" phase=return_home",home,speed,acceleration,
            home_label+" phase=return_baseline");
      }
    } else {
      for(const auto& nominal:nominal_targets_) {
        const auto q0=resolve(nominal);
        const auto nominal_label="nominal="+nominal;
        const auto entry_label=nominal_label+settings(entry_speed,entry_acceleration);
        add(entry_label+" phase=enter",q0,entry_speed,entry_acceleration,
            entry_label+" phase=baseline","BASELINE_COMPLETE",entry_label);
        for(const auto& joint:joint_names_) {
          const auto it=std::find(variables.begin(),variables.end(),joint);
          if(it==variables.end()) throw std::runtime_error("Unknown joint "+joint);
          const auto index=static_cast<size_t>(std::distance(variables.begin(),it));
          for(const double speed:scales_) for(const double acceleration:accel_scales_)
            for(int repeat=0;repeat<repetitions_;++repeat)
            for(int direction:{1,-1}) {
              auto q=q0;q[index]+=direction*delta_;
              const auto label=nominal_label+" joint="+joint+" sign="+std::to_string(direction)+
                  " repeat="+std::to_string(repeat)+" speed="+std::to_string(speed)+settings(speed,acceleration);
              add(label+" phase=excite",q,speed,acceleration,label+" phase=excite");
              add(label+" phase=return",q0,speed,acceleration,label+" phase=return","TRIAL_COMPLETE",label);
            }
        }
      }
    }
    return steps;
  }

  static int64_t trajectoryTimeNs(const builtin_interfaces::msg::Duration& t) {
    if(t.sec<0 || t.nanosec>=1000000000u) throw std::runtime_error("Invalid trajectory time");
    return int64_t(t.sec)*1000000000LL+t.nanosec;
  }

  // RViz gets one trajectory with cumulative times, not a series of previews
  // that overwrite one another. The original per-leg plans remain unchanged.
  static moveit_msgs::msg::DisplayTrajectory combinedPreview(
      const std::vector<CampaignStep>& steps, const std::string& model,
      const moveit_msgs::msg::RobotState& start, double tolerance) {
    if(steps.empty()) throw std::runtime_error("Empty campaign");
    moveit_msgs::msg::DisplayTrajectory display;
    display.model_id=model;display.trajectory_start=start;
    moveit_msgs::msg::RobotTrajectory combined;
    int64_t offset=0;
    for(const auto& step:steps) {
      const auto& traj=step.plan.trajectory_;
      const auto& jt=traj.joint_trajectory;
      if(jt.joint_names.empty() || jt.points.empty() || !traj.multi_dof_joint_trajectory.points.empty())
        throw std::runtime_error("Invalid joint-only campaign trajectory: "+step.label);
      auto names=jt.joint_names;std::sort(names.begin(),names.end());
      if(std::adjacent_find(names.begin(),names.end())!=names.end())
        throw std::runtime_error("Duplicate trajectory joints: "+step.label);
      if(combined.joint_trajectory.joint_names.empty()) combined.joint_trajectory.joint_names=jt.joint_names;
      if(jt.joint_names!=combined.joint_trajectory.joint_names)
        throw std::runtime_error("Campaign trajectory joint order changed: "+step.label);
      int64_t previous=-1;
      for(size_t i=0;i<jt.points.size();++i) {
        auto point=jt.points[i];
        const auto valid=[&](const std::vector<double>& values, bool required) {
          return ((!required && values.empty()) || values.size()==jt.joint_names.size()) &&
              std::all_of(values.begin(),values.end(),[](double v){return std::isfinite(v);});
        };
        if(!valid(point.positions,true) || !valid(point.velocities,false) ||
           !valid(point.accelerations,false) || !valid(point.effort,false))
          throw std::runtime_error("Malformed trajectory point: "+step.label);
        const auto t=trajectoryTimeNs(point.time_from_start);
        if(t<=previous) throw std::runtime_error("Non-increasing trajectory times: "+step.label);
        previous=t;
        if(i==0 && !combined.joint_trajectory.points.empty()) {
          const auto& last=combined.joint_trajectory.points.back().positions;
          for(size_t j=0;j<last.size();++j)
            if(std::abs(last[j]-point.positions[j])>tolerance)
              throw std::runtime_error("Disconnected campaign trajectories: "+step.label);
          if(t==0) continue; // The shared endpoint already appears in the preview.
        }
        const auto cumulative=offset+t;
        if(cumulative/1000000000LL>std::numeric_limits<int32_t>::max())
          throw std::runtime_error("Campaign preview duration overflow");
        point.time_from_start.sec=static_cast<int32_t>(cumulative/1000000000LL);
        point.time_from_start.nanosec=static_cast<uint32_t>(cumulative%1000000000LL);
        combined.joint_trajectory.points.push_back(std::move(point));
      }
      offset+=trajectoryTimeNs(jt.points.back().time_from_start);
    }
    display.trajectory.push_back(std::move(combined));
    return display;
  }

  void publishCampaignPreview(moveit_msgs::msg::DisplayTrajectory preview, const std::string& details) {
    auto snapshot=std::make_shared<const moveit_msgs::msg::DisplayTrajectory>(std::move(preview));
    {std::lock_guard<std::mutex> lock(preview_mutex_);campaign_preview_=snapshot;campaign_preview_details_=details;}
    display_->publish(*snapshot);
  }

  bool matchesEndpoint(const moveit::core::RobotState& state,
                       const CampaignStep& step, bool end) const {
    const auto& jt=step.plan.trajectory_.joint_trajectory;
    const auto& q=end?jt.points.back().positions:jt.points.front().positions;
    for(size_t i=0;i<jt.joint_names.size();++i) {
      const double value=state.getVariablePosition(jt.joint_names[i]);
      if(!std::isfinite(value) || !std::isfinite(q[i]) || std::abs(value-q[i])>start_tolerance_) return false;
    }
    return true;
  }

  bool planCampaign(std::vector<CampaignStep>& steps, moveit::core::RobotState& predicted) {
    const auto* jmg=predicted.getRobotModel()->getJointModelGroup(group_);
    const auto& variables=jmg->getVariableNames();
    for(size_t index=0;index<steps.size();++index) {
      if(!alive()) return false;
      auto& step=steps[index];
      auto target=predicted;
      target.setJointGroupPositions(jmg,step.target);target.update();
      if(!target.satisfiesBounds(jmg)) throw std::runtime_error("Target outside joint limits: "+step.label);
      move_group_->setStartState(predicted);
      move_group_->setMaxVelocityScalingFactor(step.velocity);
      move_group_->setMaxAccelerationScalingFactor(step.acceleration);
      if(!move_group_->setJointValueTarget(step.target))
        throw std::runtime_error("Invalid target: "+step.label);
      if(move_group_->plan(step.plan)!=moveit::core::MoveItErrorCode::SUCCESS || !alive()) {
        event("PLAN_FAILED",step.label);return false;
      }
      const auto& jt=step.plan.trajectory_.joint_trajectory;
      if(jt.points.empty() || jt.joint_names.size()!=variables.size() ||
         jt.points.front().positions.size()!=variables.size() || jt.points.back().positions.size()!=variables.size())
        throw std::runtime_error("Incomplete trajectory: "+step.label);
      auto names=jt.joint_names;auto expected=variables;
      std::sort(names.begin(),names.end());std::sort(expected.begin(),expected.end());
      if(names!=expected) throw std::runtime_error("Trajectory joints differ from planning group: "+step.label);
      if(!matchesEndpoint(predicted,step,false) || !matchesEndpoint(target,step,true))
        throw std::runtime_error("Planned trajectory start/target mismatch: "+step.label);
      for(size_t i=0;i<jt.joint_names.size();++i)
        predicted.setVariablePosition(jt.joint_names[i],jt.points.back().positions[i]);
      predicted.update();
      event("CAMPAIGN_LEG_PLANNED","leg="+std::to_string(index+1)+"/"+std::to_string(steps.size())+
          " "+step.label);
    }
    return true;
  }

  bool executeStep(const CampaignStep& step) {
    const auto fresh=currentStateWithFreshImu(step.label+" phase=before_execution");
    if(!alive() || !fresh) return false;
    if(!matchesEndpoint(*fresh,step,false)) {
      event("START_CHANGED_AFTER_APPROVAL",step.label+" campaign_invalidated=1");return false;
    }
    event("MOTION_START",step.label);
    if(!alive()) return false;
    const auto code=[&] {
      MotionExecutionScope active(motion_active_);
      return move_group_->execute(step.plan);
    }();
    event("MOTION_END",step.label+" moveit_code="+std::to_string(code.val));
    if(!alive() || code!=moveit::core::MoveItErrorCode::SUCCESS) return false;
    const auto reached=currentStateWithFreshImu(step.label+" phase=motion_result");
    if(!reached) return false;
    if(!matchesEndpoint(*reached,step,true)) {event("END_MISMATCH",step.label);return false;}
    if(!observeAndSettle(step.settle_label)) return false;
    if(!step.completion_kind.empty()) event(step.completion_kind,step.completion_details);
    return true;
  }

  template<class ExecuteStep>
  bool runApprovedSteps(const std::vector<CampaignStep>& steps,
                        const std::string& label, ExecuteStep execute) {
    // This approval is local to this immutable set of plans. No re-planning or
    // per-leg approvals occur after it; a failed/stopped campaign discards it.
    if(steps.empty() || !alive() || !approve(label)) return false;
    for(const auto& step:steps) if(!alive() || !execute(step)) return false;
    return alive();
  }

  void captureConfiguration(const std::string& campaign_id) {
    if(!configuration_enabled_) {
      event("CONFIGURATION_SKIPPED","campaign="+campaign_id+" reason=disabled");return;
    }
    hb_robot_awp::msg::AwpConfiguration result;
    result.header.stamp=now();result.header.frame_id=configuration_reference_;
    result.campaign_id=campaign_id;result.reference_frame=configuration_reference_;
    result.platform_frame=configuration_platform_;result.requested_samples=configuration_samples_;
    const auto start_ns=now().nanoseconds();
    const auto deadline=Clock::now()+std::chrono::duration<double>(configuration_timeout_);
    event("CONFIGURATION_CAPTURE_START","campaign="+campaign_id+" reference="+configuration_reference_+
        " platform="+configuration_platform_+" samples="+std::to_string(configuration_samples_));
    std::string failure;
    try {
      // Only subscribe during this bounded stationary capture. The main executor
      // processes TF callbacks while this campaign worker waits; no motion here.
      tf2_ros::Buffer buffer(get_clock());
      tf2_ros::TransformListener listener(buffer,shared_from_this(),false);
      while(alive() && Clock::now()<deadline && result.accepted_samples<result.requested_samples) {
        try {
          const auto sample=buffer.lookupTransform(configuration_reference_,configuration_platform_,tf2::TimePointZero);
          if(!awp_excitation::addConfigurationSample(result,sample,start_ns,now().nanoseconds(),configuration_max_age_))
            ++result.rejected_samples;
        } catch(const tf2::TransformException& e) {++result.lookup_failures;failure=e.what();}
        if(result.accepted_samples<result.requested_samples) std::this_thread::sleep_for(20ms);
      }
    } catch(const std::exception& e) {failure=e.what();}
    awp_excitation::summarizeConfiguration(result);
    if(!result.valid && !failure.empty()) result.reason+="; "+failure;
    if(!alive()) result.reason+="; campaign stopped";
    configuration_pub_->publish(result);
    event("CONFIGURATION_CAPTURE_RESULT","campaign="+campaign_id+" valid="+std::to_string(result.valid)+
        " complete="+std::to_string(result.complete)+" samples="+std::to_string(result.accepted_samples)+
        " reason="+result.reason);
    // Missing/partial metadata does not stop an otherwise authorized experiment.
  }

  void run() {
    const auto campaign_id=std::to_string(now().nanoseconds());
    const auto campaign="campaign="+campaign_id;
    hb_robot_awp::msg::AwpConfiguration configuration_pending;
    configuration_pending.header.stamp=now();configuration_pending.header.frame_id=configuration_reference_;
    configuration_pending.campaign_id=campaign_id;configuration_pending.reference_frame=configuration_reference_;
    configuration_pending.platform_frame=configuration_platform_;
    configuration_pending.requested_samples=configuration_samples_;
    configuration_pending.reason=!configuration_enabled_ ? "disabled" :
        !execute_motion_ ? "preview_only: no stationary capture" : "pending: awaiting settled home";
    configuration_pub_->publish(configuration_pending);
    event("CAMPAIGN_START",campaign+" home="+home_+" delta_rad="+std::to_string(delta_)+
        " velocity_levels="+std::to_string(scales_.size())+
        " acceleration_levels="+std::to_string(accel_scales_.size())+
        " repetitions="+std::to_string(repetitions_)+" approval_scope=whole_campaign");
    try {
      auto initial=currentStateWithFreshImu(campaign+" phase=planning_start");
      if(!initial) {event("CAMPAIGN_ABORT",campaign+" reason=feedback_unavailable");return;}
      const auto* jmg=initial->getRobotModel()->getJointModelGroup(group_);
      const auto named=[&](const std::string& name) {
        const auto names=move_group_->getNamedTargets();
        if(std::find(names.begin(),names.end(),name)==names.end())
          throw std::runtime_error("Named target unavailable: "+name);
        auto state=*initial;
        state.setVariablePositions(move_group_->getNamedTargetValues(name));state.update();
        std::vector<double> q;state.copyJointGroupPositions(jmg,q);return q;
      };
      auto steps=makeSchedule(jmg->getVariableNames(),named);
      auto predicted=*initial;
      if(!planCampaign(steps,predicted)) {event("CAMPAIGN_ABORT",campaign+" reason=planning_failed");return;}
      moveit_msgs::msg::RobotState start;
      moveit::core::robotStateToRobotStateMsg(*initial,start);
      auto preview=combinedPreview(steps,initial->getRobotModel()->getName(),start,start_tolerance_);
      if(!alive()) {event("CAMPAIGN_ABORT",campaign+" reason=stopped");return;}
      const auto details=campaign+" legs="+std::to_string(steps.size())+
          " points="+std::to_string(preview.trajectory.front().joint_trajectory.points.size())+
          " preview_topic="+display_->get_topic_name()+
          " approval_scope=whole_campaign";
      publishCampaignPreview(std::move(preview),details);
      event("CAMPAIGN_PLAN_READY",details);
      if(!execute_motion_) {event("PREVIEW_COMPLETE",details);return;}
      const auto fresh=currentStateWithFreshImu(campaign+" phase=before_approval");
      if(!fresh || !matchesEndpoint(*fresh,steps.front(),false)) {
        event("CAMPAIGN_ABORT",campaign+" reason=start_changed_during_planning");return;
      }
      bool configuration_captured=false;
      const bool completed=runApprovedSteps(steps,details,[&](const CampaignStep& step){
        if(!executeStep(step)) return false;
        if(!configuration_captured) {
          configuration_captured=true;captureConfiguration(campaign_id);
        }
        return alive();
      });
      event(completed?"CAMPAIGN_COMPLETE":"CAMPAIGN_ABORT",campaign);
      if(!completed) requestStop("Campaign rejected, stopped or step failed");
    } catch(const std::exception& e) {
      event("CAMPAIGN_EXCEPTION",campaign+" reason="+e.what());
      requestStop("Exception");
    }
  }
  bool cutting_;
  bool configuration_enabled_=false;
  std::string configuration_reference_,configuration_platform_;
  int configuration_samples_=10;
  double configuration_timeout_=3.0,configuration_max_age_=0.5;
  rclcpp::Publisher<hb_robot_awp::msg::AwpConfiguration>::SharedPtr configuration_pub_;
  std::string group_,home_;
  std::vector<std::string> nominal_targets_,joint_names_;
  std::vector<double> scales_,accel_scales_;
  double delta_max_ = 1.0;
  double delta_,min_observation_,settle_timeout_,settle_hold_,settle_window_;
  double accel_rms_limit_,gyro_rms_limit_,max_sample_age_,start_tolerance_,planning_time_;
  double imu_dropout_grace_=1.0;
  bool imu_dropout_reported_=false; // accessed only by mutually exclusive callbacks
  bool approval_feedback_reported_=false; // accessed only by mutually exclusive callbacks
  int repetitions_;
  bool execute_motion_,require_approval_;
  std::shared_ptr<MGI> move_group_;
  std::mutex mutex_;
  std::condition_variable cv_;
  bool k4a_enabled_=true,k4a_required_=true;
  awp_excitation::SettlingPolicy k4a_policy_;
  std::array<std::string,3> imu_topics_;
  std::array<ImuChannel,3> imu_;
  sensor_msgs::msg::JointState joint_state_;
  Clock::time_point joint_received_{};
  bool approval_pending_=false,approved_=false,rejected_=false;
  std::atomic<bool> initialized_{false},busy_{false},stop_{false},fault_latched_{false};
  std::atomic<bool> motion_active_{false};
  std::thread worker_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr events_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_;
  std::mutex preview_mutex_;
  std::shared_ptr<const moveit_msgs::msg::DisplayTrajectory> campaign_preview_;
  std::string campaign_preview_details_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr preview_service_;
  rclcpp::CallbackGroup::SharedPtr preview_callbacks_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr uni_sub_,mpu_sub_,k4a_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motion_fault_sub_;
  rclcpp::Subscription<TaskState>::SharedPtr task_sub_;
  rclcpp::Service<Approval>::SharedPtr approval_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_,stop_service_;
  rclcpp::Publisher<hb_robot_awp::msg::ImuSettling>::SharedPtr imu_metrics_;
  rclcpp::TimerBase::SharedPtr watchdog_,metrics_timer_;
};
