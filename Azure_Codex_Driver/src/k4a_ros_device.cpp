// Copyright (c) Microsoft Corporation. All rights reserved.
// Licensed under the MIT License.

// Associated header
//
#include "azure_kinect_ros2_driver_codex/k4a_ros_device.h"


// System headers
//
#include <thread>
#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <turbojpeg.h>

#include <vector>

// Library headers
//
#include <angles/angles.h>
#include <opencv2/core.hpp>
#include <k4a/k4a.hpp>

//#include <sensor_msgs/distortion_models.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>


// Project headers
//
#include "azure_kinect_ros2_driver_codex/k4a_ros_types.h"



using namespace sensor_msgs;
using namespace image_transport;
using namespace std;


K4AROS2Device::K4AROS2Device()
    : Node("k4a_ros2_node_codex"),
      qos_(1),
      process_cloud_(false),
      last_capture_time_usec_(0),
      last_imu_time_usec_(0),
      imu_stream_end_of_file_(false)
{

  RCLCPP_INFO_STREAM(this->get_logger(), "Initializing " << this->get_name() << "...");

  // Collect ROS parameters from the param server or from the command line

  calibration_data_ = std::make_unique<K4ACalibrationTransformData>(this);


  // Declare the params
  std::string pSensorSn = this->declare_parameter<std::string>("sensor_sn", "");
  this->declare_parameter<bool>("depth_enabled", true);
  this->declare_parameter<std::string>("depth_mode", "NFOV_UNBINNED");
  this->declare_parameter<bool>("color_enabled", true);
  std::string pColorFormat = this->declare_parameter<std::string>("color_format", "bgra");
  this->declare_parameter<std::string>("color_resolution", "1536P");
  this->declare_parameter<int>("fps", 30);
  this->declare_parameter<bool>("point_cloud", false);
  this->declare_parameter<bool>("rgb_point_cloud", false);
  this->declare_parameter<bool>("point_cloud_in_depth_frame", true);
  this->declare_parameter<std::string>("tf_prefix", std::string());
  std::string pRecordingFile = this->declare_parameter<std::string>("recording_file", "");
  this->declare_parameter<bool>("recording_loop_enabled", false);
  this->declare_parameter<bool>("body_tracking_enabled", false);
  this->declare_parameter<int>("imu_rate_target", 100);
  this->declare_parameter<bool>("rescale_ir_to_mono8", false);
  this->declare_parameter<float>("ir_mono8_scaling_factor", 1.0f);;
  this->declare_parameter<int>("wired_sync_mode", 0);
  this->declare_parameter<int>("subordinate_delay_off_master_usec", 0);
  // Startup-only pipeline controls. Keep ROS color output unchanged while moving
  // JPEG decoding out of the SDK USB callback and into the bounded worker.
  rcl_interfaces::msg::ParameterDescriptor startup_only;
  startup_only.read_only = true;
  declare_parameter<bool>("rgb_ir_correction_enabled", false, startup_only);
  declare_parameter<std::string>("rgb_ir_correction_file", "", startup_only);
  driver_color_decode_ = this->declare_parameter<bool>("driver_color_decode", true, startup_only);
  capture_timeout_ms_ = this->declare_parameter<int>("capture_timeout_ms", 1000, startup_only);
  recovery_max_attempts_ = this->declare_parameter<int>("recovery_max_attempts", 3, startup_only);
  recovery_backoff_ms_ = this->declare_parameter<int>("recovery_backoff_ms", 500, startup_only);
  max_capture_age_ms_ = this->declare_parameter<int>("max_capture_age_ms", 250, startup_only);
  const auto slew_ppm = declare_parameter<int>("timestamp_max_slew_ppm", 500, startup_only);
  const auto window_ms = declare_parameter<int>("timestamp_filter_window_ms", 2000, startup_only);
  const bool native_transport = declare_parameter<bool>("native_mjpeg_transport", true, startup_only);
  if (capture_timeout_ms_ < 100 || recovery_max_attempts_ < 0 ||
      recovery_backoff_ms_ < 0 || max_capture_age_ms_ < 0 || slew_ppm < 1 || slew_ppm > 1000 ||
      window_ms < 100 || window_ms > 10000)
  {
    throw std::invalid_argument("Invalid capture timeout, recovery, or frame age parameter");
  }

  timestamp_mapper_ = std::make_unique<azure_kinect_ros2_driver_codex::TimestampMapper>(
      static_cast<int64_t>(window_ms) * 1000000, slew_ppm);
  native_color_transport_ = native_transport && driver_color_decode_ && pColorFormat == "bgra" && pRecordingFile.empty();

  // TODO: QoS
  //int pQosReliability = this->declare_parameter<int>("qos_reliability", 1);
  //int pQosDurability = this->declare_parameter<int>("qos_durability", 1);

  if (pRecordingFile != "")
  {
    // Replace the first "~"
    std::string home_dir = getenv("HOME");
    std::size_t pos = pRecordingFile.find("~");
    if (pos != std::string::npos)
    {
      pRecordingFile.replace(pos, 1, home_dir);
    }

    RCLCPP_INFO(this->get_logger(), "Node is started in playback mode");
    RCLCPP_INFO_STREAM(this->get_logger(), "Try to open recording file " << pRecordingFile);

    // Open recording file and print its length
    k4a_playback_handle_ = k4a::playback::open(pRecordingFile.c_str());
    auto recording_length = k4a_playback_handle_.get_recording_length();
    RCLCPP_INFO_STREAM(this->get_logger(), "Successfully opened recording file. Recording is " << recording_length.count() / 1000000
                                                                         << " seconds long");

    // Get the recordings configuration to overwrite node parameters
    k4a_record_configuration_t record_config = k4a_playback_handle_.get_record_configuration();

    // Overwrite fps param with recording configuration for a correct loop rate in the frame publisher thread
    switch (record_config.camera_fps)
    {
      case K4A_FRAMES_PER_SECOND_5:
        this->set_parameter(rclcpp::Parameter("fps", 5));
        break;
      case K4A_FRAMES_PER_SECOND_15:
        this->set_parameter(rclcpp::Parameter("fps", 15));
        break;
      case K4A_FRAMES_PER_SECOND_30:
        this->set_parameter(rclcpp::Parameter("fps", 30));
        break;
      default:
        break;
    };

    // Disable color if the recording has no color track
    //if (params_.color_enabled && !record_config.color_track_enabled)
    if (this->get_parameter("color_enabled").as_bool() && !record_config.color_track_enabled)
    {
      RCLCPP_WARN(this->get_logger(), "Disabling color and rgb_point_cloud because recording has no color track");
      this->set_parameter(rclcpp::Parameter("color_enabled", false));
      this->set_parameter(rclcpp::Parameter("point_cloud", false));
    }
    // This is necessary because at the moment there are only checks in place which use BgraPixel size
    else if (this->get_parameter("color_enabled").as_bool() && record_config.color_track_enabled)
    {
      if (pColorFormat == "jpeg" && record_config.color_format != K4A_IMAGE_FORMAT_COLOR_MJPG)
      {
        RCLCPP_FATAL(this->get_logger(), "Converting color images to K4A_IMAGE_FORMAT_COLOR_MJPG is not supported.");
        rclcpp::shutdown();
        return;
      }
      if (pColorFormat == "bgra" && record_config.color_format != K4A_IMAGE_FORMAT_COLOR_BGRA32)
      {
        k4a_playback_handle_.set_color_conversion(K4A_IMAGE_FORMAT_COLOR_BGRA32);
      }
    }

    // Disable depth if the recording has neither ir track nor depth track
    if (!record_config.ir_track_enabled && !record_config.depth_track_enabled)
    {
      if (this->get_parameter("depth_enabled").as_bool())
      {
        RCLCPP_WARN(this->get_logger(), "Disabling depth because recording has neither ir track nor depth track");
        this->set_parameter(rclcpp::Parameter("depth_enabled", false));
      }
    }

    // Disable depth if the recording has no depth track
    if (!record_config.depth_track_enabled)
    {
      RCLCPP_WARN(this->get_logger(), "No depth track in recording");
      if (this->get_parameter("point_cloud").as_bool())
      {
        RCLCPP_WARN(this->get_logger(), "Disabling point cloud because recording has no depth track");
        this->set_parameter(rclcpp::Parameter("point_cloud", false));
      }
      if (this->get_parameter("rgb_point_cloud").as_bool())
      {
        RCLCPP_WARN(this->get_logger(), "Disabling rgb point cloud because recording has no depth track");
        this->set_parameter(rclcpp::Parameter("rgb_point_cloud", false));
      }
    }
    RCLCPP_INFO(this->get_logger(), "Recording has depth track");

  }
  else
  {
    // Print all parameters
    RCLCPP_INFO(this->get_logger(), "K4A Parameters:");

    std::vector<std::string> param_names = {"sensor_sn", "depth_enabled", "depth_mode","color_enabled",
                                            "color_format", "color_resolution","fps", "point_cloud",
                                            "rgb_point_cloud", "point_cloud_in_depth_frame", "tf_prefix",
                                            "recording_file", "recording_loop_enabled", "imu_rate_target",
                                            "wired_sync_mode", "subordinate_delay_off_master_usec"};
    std::vector<rclcpp::Parameter> params = this->get_parameters(param_names);
    for (auto &param : params)
    {
      RCLCPP_INFO(this->get_logger(), "param name: %s, value: %s",
                  param.get_name().c_str(), param.value_to_string().c_str());
    }


    // Setup the K4A device
    uint32_t k4a_device_count = k4a::device::get_installed_count();

    RCLCPP_INFO_STREAM(this->get_logger(), "Found " << k4a_device_count << " sensors");

    if (pSensorSn != "")
    {
      RCLCPP_INFO_STREAM(this->get_logger(), "Searching for sensor with serial number: " << pSensorSn);
    }
    else
    {
      RCLCPP_INFO(this->get_logger(), "No serial number provided: picking first sensor");
      RCLCPP_WARN_EXPRESSION(this->get_logger(), k4a_device_count > 1, "Multiple sensors connected! Picking first sensor.");
    }

    for (uint32_t i = 0; i < k4a_device_count; i++)
    {
      k4a::device device;
      try
      {
        device = k4a::device::open(i);
      }
      catch (const std::exception&)
      {
        RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to open K4A device at index " << i);
        continue;
      }

      RCLCPP_INFO_STREAM(this->get_logger(), "K4A[" << i << "] : " << device.get_serialnum());

      // Try to match serial number
      if (pSensorSn!= "")
      {
        if (device.get_serialnum() == pSensorSn)
        {
          k4a_device_ = std::move(device);
          break;
        }
      }
      // Pick the first device
      else if (i == 0)
      {
        k4a_device_ = std::move(device);
        break;
      }
    }

    if (!k4a_device_)
    {
      RCLCPP_FATAL(this->get_logger(), "Failed to open a K4A device. Cannot continue.");
      rclcpp::shutdown();
      return;
    }

    RCLCPP_INFO_STREAM(this->get_logger(), "K4A Serial Number: " << k4a_device_.get_serialnum());

    k4a_hardware_version_t version_info = k4a_device_.get_version();

    RCLCPP_INFO(this->get_logger(), "RGB Version: %d.%d.%d", version_info.rgb.major, version_info.rgb.minor, version_info.rgb.iteration);

    RCLCPP_INFO(this->get_logger(), "Depth Version: %d.%d.%d", version_info.depth.major, version_info.depth.minor,
             version_info.depth.iteration);

    RCLCPP_INFO(this->get_logger(), "Audio Version: %d.%d.%d", version_info.audio.major, version_info.audio.minor,
             version_info.audio.iteration);

    RCLCPP_INFO(this->get_logger(), "Depth Sensor Version: %d.%d.%d", version_info.depth_sensor.major, version_info.depth_sensor.minor,
             version_info.depth_sensor.iteration);
  }


  // TODO: QoS Params
  // qos_.history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  // qos_.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  // qos_.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
  qos_.history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  qos_.keep_last(1);
  qos_.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  qos_.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

  std::string topic_prefix = "k4a/";
  rgbd_publisher_ = create_publisher<RGBDFrame>(topic_prefix + "rgbd", qos_);


  // Register our topics
  if (pColorFormat == "jpeg")
  {
    // JPEG images are directly published on 'rgb/image_raw/compressed' so that
    // others can subscribe to 'rgb/image_raw' with compressed_image_transport.
    // This technique is described in:
    // http://wiki.ros.org/compressed_image_transport#Publishing_compressed_images_directly

    // I guess CompressedImage cannot use CameraPublisher. It needs its own separate publishers for the image
    // and the camera_info. https://answers.ros.org/question/385599/how-to-publish-a-compressedimage-in-ros2-foxy/
    rgb_jpeg_publisher_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "rgb/image_raw/compressed", qos_);

    rgb_cam_info_jpeg_publisher_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        "rgb/camera_info", qos_);

    RCLCPP_INFO_STREAM(this->get_logger(),
                       "Advertised on topic: " << rgb_jpeg_publisher_->get_topic_name());
  }
else if (pColorFormat == "bgra")
  {
    if (native_color_transport_)
    {
      native_rgb_publisher_ = create_publisher<sensor_msgs::msg::Image>(topic_prefix + "rgb/image_raw", qos_);
      native_rgb_info_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>(topic_prefix + "rgb/camera_info", qos_);
      native_mjpeg_publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(topic_prefix + "rgb/image_raw/compressed", qos_);
    }
    else
    {
      rgb_raw_publisher_ = image_transport::create_camera_publisher(this,
          topic_prefix + "rgb/image_raw", qos_.get_rmw_qos_profile());
    }
  }

  depth_raw_publisher_ = image_transport::create_camera_publisher(this,
                                                                  topic_prefix + "depth/image_raw",
                                                                  qos_.get_rmw_qos_profile());
  RCLCPP_INFO_STREAM(this->get_logger(),
                     "Advertised on topic: " << depth_raw_publisher_.getTopic());

  depth_rect_publisher_ = image_transport::create_camera_publisher(this,
                                                                   topic_prefix + "depth_to_rgb/image_raw",
                                                                   qos_.get_rmw_qos_profile());
  RCLCPP_INFO_STREAM(this->get_logger(),
                     "Advertised on topic: " << depth_rect_publisher_.getTopic());
  rgb_rect_publisher_ = image_transport::create_camera_publisher(this,
                                                                 topic_prefix + "rgb_to_depth/image_raw",
                                                                 qos_.get_rmw_qos_profile());
  RCLCPP_INFO_STREAM(this->get_logger(),
                     "Advertised on topic: " << rgb_rect_publisher_.getTopic());
  ir_raw_publisher_ = image_transport::create_camera_publisher(this,
                                                               topic_prefix + "ir/image_raw",
                                                               qos_.get_rmw_qos_profile());
  RCLCPP_INFO_STREAM(this->get_logger(),
                     "Advertised on topic: " << ir_raw_publisher_.getTopic());

  imu_orientation_publisher_ = create_publisher<sensor_msgs::msg::Imu>(topic_prefix + "imu",
                                                                       qos_);
  RCLCPP_INFO_STREAM(get_logger(),
                     "Advertised on topic: " << imu_orientation_publisher_->get_topic_name());

  if (this->get_parameter("point_cloud").as_bool() || this->get_parameter("rgb_point_cloud").as_bool()) {
    process_cloud_ = true;
    pointcloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(topic_prefix + "points2",
                                                                            qos_);
  }

  diagnostics_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/diagnostics", 1);
  diagnostics_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publishDiagnostics(); });

}

K4AROS2Device::~K4AROS2Device()
{
  running_ = false;
  pending_capture_.close();
  // Capture uses a finite SDK wait. No SDK handle is closed while a worker uses it.
  if (capture_thread_.joinable()) capture_thread_.join();
  if (frame_publisher_thread_.joinable()) frame_publisher_thread_.join();
  if (imu_publisher_thread_.joinable()) imu_publisher_thread_.join();
  stopImu();
  stopCameras();
  if (k4a_playback_handle_) k4a_playback_handle_.close();
}

void K4AROS2Device::workerFailed(const char* worker, const std::exception& error)
{
  RCLCPP_ERROR(get_logger(), "%s failed: %s", worker, error.what());
  failed_ = true;
  running_ = false;
  pending_capture_.close();
  // Keep the executor alive to publish an explicit ERROR health state.
}

k4a_result_t K4AROS2Device::startCameras()
{
  if (running_ || !rclcpp::ok()) return K4A_RESULT_FAILED;
  if (K4AROSDeviceParams::GetDeviceConfig(&device_config_, this) != K4A_RESULT_SUCCEEDED)
    return K4A_RESULT_FAILED;

  depth_enabled_ = get_parameter("depth_enabled").as_bool();
  color_enabled_ = get_parameter("color_enabled").as_bool();
  color_format_ = get_parameter("color_format").as_string();
  rgb_cloud_ = get_parameter("rgb_point_cloud").as_bool();
  cloud_in_depth_ = get_parameter("point_cloud_in_depth_frame").as_bool();
  rescale_ir_ = get_parameter("rescale_ir_to_mono8").as_bool();
  ir_scale_ = get_parameter("ir_mono8_scaling_factor").as_double();
  try
  {
    if (k4a_device_)
    {
      if (get_parameter("use_sim_time").as_bool())
        throw std::invalid_argument("Live device timestamp mapping requires use_sim_time=false");
      calibration_data_->initialize(k4a_device_, device_config_.depth_mode, device_config_.color_resolution);
      if (driver_color_decode_ && color_enabled_ && color_format_ == "bgra")
      {
        jpeg_decoder_ = std::make_unique<azure_kinect_ros2_driver_codex::MjpegDecoder>();
        device_config_.color_format = K4A_IMAGE_FORMAT_COLOR_MJPG;
      }
      k4a_device_.start_cameras(&device_config_);
      cameras_started_ = true;
    }
    else if (k4a_playback_handle_)
    {
      calibration_data_->initialize(k4a_playback_handle_);
    }
    else return K4A_RESULT_FAILED;

    depth_raw_camerainfo_msg_ = std::make_shared<sensor_msgs::msg::CameraInfo>();
    rgb_raw_camerainfo_msg_ = std::make_shared<sensor_msgs::msg::CameraInfo>();
    calibration_data_->getDepthCameraInfo(depth_raw_camerainfo_msg_);
    calibration_data_->getRgbCameraInfo(rgb_raw_camerainfo_msg_);
    running_ = true;
    frame_publisher_thread_ = std::thread([this] {
      try { framePublisherThread(); }
      catch (const std::exception& e) { workerFailed("Frame worker", e); }
    });
    if (k4a_device_)
      capture_thread_ = std::thread([this] {
        try { captureThread(); }
        catch (const std::exception& e) { workerFailed("Capture worker", e); }
      });
    return K4A_RESULT_SUCCEEDED;
  }
  catch (const std::exception& e)
  {
    workerFailed("Camera startup", e);
    return K4A_RESULT_FAILED;
  }
}

k4a_result_t K4AROS2Device::startImu()
{
  try
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    if (!running_) return K4A_RESULT_FAILED;
    if (k4a_device_)
    {
      k4a_device_.start_imu();
      imu_started_ = true;
    }
    imu_publisher_thread_ = std::thread([this] {
      try { imuPublisherThread(); }
      catch (const std::exception& e) { workerFailed("IMU worker", e); }
    });
    return K4A_RESULT_SUCCEEDED;
  }
  catch (const std::exception& e)
  {
    workerFailed("IMU startup", e);
    return K4A_RESULT_FAILED;
  }
}

void K4AROS2Device::stopCameras()
{
  if (k4a_device_ && cameras_started_)
  {
    k4a_device_.stop_cameras();
    cameras_started_ = false;
  }
}

void K4AROS2Device::stopImu()
{
  std::lock_guard<std::mutex> lock(imu_mutex_);
  if (k4a_device_ && imu_started_)
  {
    k4a_device_.stop_imu();
    imu_started_ = false;
  }
}

bool K4AROS2Device::recoverStreams()
{
  recovering_ = true;
  timestamp_ready_ = false;
  timestamp_mapper_->reset();
  ++timestamp_device_resets_;
  pending_capture_.clear();
  ++stream_generation_;
  // Blocks only IMU reads, not ROS publishing or capture-buffer destruction.
  std::unique_lock<std::mutex> lock(imu_mutex_);
  const bool restart_imu = imu_started_;
  for (int attempt = 0; attempt < recovery_max_attempts_ && running_ && rclcpp::ok(); ++attempt)
  {
    if (imu_started_) { k4a_device_.stop_imu(); imu_started_ = false; }
    stopCameras();
    // Interruptible backoff; never sleep indefinitely during shutdown.
    const auto until = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<int64_t>(recovery_backoff_ms_) * (attempt + 1));
    while (running_ && rclcpp::ok() && std::chrono::steady_clock::now() < until)
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (!running_ || !rclcpp::ok()) break;
    try
    {
      k4a_device_.start_cameras(&device_config_);
      cameras_started_ = true;
      if (restart_imu) { k4a_device_.start_imu(); imu_started_ = true; }
      ++stream_restarts_;
      recovering_ = false;
      RCLCPP_WARN(get_logger(), "Camera streams restarted; awaiting fresh captures");
      return true;
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(get_logger(), "Stream restart %d/%d failed: %s",
                   attempt + 1, recovery_max_attempts_, e.what());
    }
  }
  recovering_ = false;
  if (running_ && rclcpp::ok())
    workerFailed("Recovery", std::runtime_error("Stream restart budget exhausted"));
  return false;
}

void K4AROS2Device::captureThread()
{
  auto last_success = std::chrono::steady_clock::now();
  const auto healthy_frame_count = static_cast<unsigned int>(get_parameter("fps").as_int());
  unsigned int unstable_restarts = 0;
  unsigned int healthy_captures = 0;
  while (running_ && rclcpp::ok())
  {
    k4a::capture capture;
    try
    {
      if (stream_restart_requested_.exchange(false))
        throw std::runtime_error("IMU requested stream recovery");
      if (!k4a_device_.get_capture(&capture, std::chrono::milliseconds(100)))
      {
        if (std::chrono::steady_clock::now() - last_success <
            std::chrono::milliseconds(capture_timeout_ms_)) continue;
        throw std::runtime_error("No capture within capture_timeout_ms");
      }
      const auto now = std::chrono::steady_clock::now();
      last_success = now;
      last_capture_steady_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
      ++captures_received_;
      auto reference = capture.get_depth_image();
      if (!reference) reference = capture.get_ir_image();
      if (!reference) reference = capture.get_color_image();
      if (!reference) continue;
      const auto steady_before = std::chrono::steady_clock::now().time_since_epoch();
      const auto ros_now = this->now().nanoseconds();
      const auto steady_after = std::chrono::steady_clock::now().time_since_epoch();
      const auto estimate = timestamp_mapper_->observe(reference.get_device_timestamp().count() * 1000,
          reference.get_system_timestamp().count(), ros_now,
          std::chrono::duration_cast<std::chrono::nanoseconds>(steady_before).count(),
          std::chrono::duration_cast<std::chrono::nanoseconds>(steady_after).count());
      if (!estimate.ready) { ++timestamp_rejected_samples_; continue; }
      timestamp_offset_ns_ = estimate.offset_ns;
      timestamp_ready_ = true;
      arrival_residual_ns_ = estimate.arrival_residual_ns;
      if (estimate.device_reset)
      {
        ++timestamp_device_resets_;
        RCLCPP_WARN(get_logger(), "Device clock moved backwards; re-anchoring timestamps");
      }
      if (estimate.ros_clock_jump)
      {
        ++timestamp_ros_clock_jumps_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "ROS/wall clock stepped; updating timestamp epoch");
      }
      // Reset the failure budget only after a full second of healthy frames.
      if (healthy_captures < healthy_frame_count) ++healthy_captures;
      if (healthy_captures >= healthy_frame_count)
        unstable_restarts = 0;
      if (pending_capture_.push(CapturePacket{std::move(capture), stream_generation_.load(), estimate.offset_ns})) ++captures_replaced_;
    }
    catch (const std::exception& e)
    {
      if (!running_ || !rclcpp::ok()) break;
      ++capture_errors_;
      healthy_captures = 0;
      RCLCPP_ERROR(get_logger(), "Capture stream failed: %s", e.what());
      if (++unstable_restarts > static_cast<unsigned int>(recovery_max_attempts_))
      {
        workerFailed("Capture", std::runtime_error("Repeated stream failures; recovery budget exhausted"));
        break;
      }
      if (!recoverStreams()) break;
      last_success = std::chrono::steady_clock::now();
    }
  }
  pending_capture_.close();
  stopImu();
  stopCameras();
}

void K4AROS2Device::ensureDepthToColor(const k4a::capture& capture)
{
  if (!depth_to_color_ready_)
  {
    calibration_data_->k4a_transformation_.depth_image_to_color_camera(
        capture.get_depth_image(), &calibration_data_->transformed_depth_image_);
    depth_to_color_ready_ = true;
  }
}

void K4AROS2Device::ensureColorToDepth(const k4a::capture& capture)
{
  if (!color_to_depth_ready_)
  {
    calibration_data_->k4a_transformation_.color_image_to_depth_camera(
        capture.get_depth_image(), capture.get_color_image(), &calibration_data_->transformed_rgb_image_);
    color_to_depth_ready_ = true;
  }
}

bool K4AROS2Device::decodeColor(k4a::capture& capture,
    const std::shared_ptr<sensor_msgs::msg::Image>& direct_output)
{
  auto encoded = capture.get_color_image();
  if (!encoded || encoded.get_format() != K4A_IMAGE_FORMAT_COLOR_MJPG) return true;
  k4a::image decoded;
  if (jpeg_decoder_ && direct_output)
  {
    direct_output->width = calibration_data_->getColorWidth();
    direct_output->height = calibration_data_->getColorHeight();
    direct_output->encoding = sensor_msgs::image_encodings::BGRA8;
    direct_output->is_bigendian = false;
    direct_output->step = direct_output->width * 4;
    direct_output->data.resize(static_cast<size_t>(direct_output->step) * direct_output->height);
    if (jpeg_decoder_->decodeInto(encoded, direct_output->width, direct_output->height,
        direct_output->data.data(), direct_output->data.size(), direct_output->step))
    {
      // SDK registration can read the same ROS-owned pixels without a BGRA copy.
      // Keep their owner alive until every SDK image reference has been released.
      auto owner = std::make_unique<std::shared_ptr<sensor_msgs::msg::Image>>(direct_output);
      decoded = k4a::image::create_from_buffer(K4A_IMAGE_FORMAT_COLOR_BGRA32,
          direct_output->width, direct_output->height, direct_output->step,
          direct_output->data.data(), direct_output->data.size(),
          [](void*, void* context) { delete static_cast<std::shared_ptr<sensor_msgs::msg::Image>*>(context); }, owner.get());
      owner.release();
      k4a_image_set_device_timestamp_usec(decoded.handle(), encoded.get_device_timestamp().count());
      k4a_image_set_system_timestamp_nsec(decoded.handle(), encoded.get_system_timestamp().count());
      ++direct_color_decodes_;
    }
  }
  else if (jpeg_decoder_)
    decoded = jpeg_decoder_->decode(encoded, calibration_data_->getColorWidth(), calibration_data_->getColorHeight());
  if (!decoded)
  {
    ++decode_errors_;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropping malformed color frame; retaining depth/IR");
    capture.set_color_image(k4a::image{});
    return false;
  }
  capture.set_color_image(decoded);
  return true;
}

k4a_result_t K4AROS2Device::getDepthFrame(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::Image>& depth_image,
                                         bool rectified = false)
{
  k4a::image k4a_depth_frame = capture.get_depth_image();

  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render depth frame: no frame");
    return K4A_RESULT_FAILED;
  }

  if (rectified)
  {
    ensureDepthToColor(capture);

    return renderDepthToROS(depth_image, calibration_data_->transformed_depth_image_);
  }

  return renderDepthToROS(depth_image, k4a_depth_frame);
}

k4a_result_t K4AROS2Device::renderDepthToROS(std::shared_ptr<sensor_msgs::msg::Image>& depth_image, k4a::image& k4a_depth_frame)
{
  cv::Mat depth_frame_buffer_mat(k4a_depth_frame.get_height_pixels(), k4a_depth_frame.get_width_pixels(), CV_16UC1,
                                 k4a_depth_frame.get_buffer(), k4a_depth_frame.get_stride_bytes());
  if (!depth_image) depth_image = std::make_shared<sensor_msgs::msg::Image>();
  depth_image->height = k4a_depth_frame.get_height_pixels();
  depth_image->width = k4a_depth_frame.get_width_pixels();
  depth_image->encoding = sensor_msgs::image_encodings::TYPE_32FC1;
  depth_image->is_bigendian = false;
  depth_image->step = depth_image->width * sizeof(float);
  depth_image->data.resize(static_cast<size_t>(depth_image->step) * depth_image->height);
  // Convert directly into ROS-owned storage, without an intermediate float image
  // and cv_bridge copy. Preserve metre-valued 32FC1 output.
  cv::Mat output(depth_image->height, depth_image->width, CV_32FC1, depth_image->data.data(), depth_image->step);
  depth_frame_buffer_mat.convertTo(output, CV_32FC1, 0.001);

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::getIrFrame(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::Image>& ir_image)
{
  k4a::image k4a_ir_frame = capture.get_ir_image();

  if (!k4a_ir_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render IR frame: no frame");
    return K4A_RESULT_FAILED;
  }

  return renderIrToROS(ir_image, k4a_ir_frame);
}

k4a_result_t K4AROS2Device::renderIrToROS(std::shared_ptr<sensor_msgs::msg::Image>& image, k4a::image& source)
{
  if (!image) image = std::make_shared<sensor_msgs::msg::Image>();
  image->width = source.get_width_pixels();
  image->height = source.get_height_pixels();
  image->encoding = rescale_ir_ ? sensor_msgs::image_encodings::MONO8 : sensor_msgs::image_encodings::MONO16;
  image->is_bigendian = false;
  image->step = image->width * (rescale_ir_ ? 1 : 2);
  image->data.resize(static_cast<size_t>(image->step) * image->height);
  cv::Mat input(image->height, image->width, CV_16UC1, source.get_buffer(), source.get_stride_bytes());
  cv::Mat output(image->height, image->width, rescale_ir_ ? CV_8UC1 : CV_16UC1, image->data.data(), image->step);
  if (rescale_ir_) input.convertTo(output, CV_8UC1, ir_scale_);
  else input.copyTo(output);
  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::getJpegRgbFrame(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::CompressedImage> jpeg_image)
{
  k4a::image k4a_jpeg_frame = capture.get_color_image();

  if (!k4a_jpeg_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render Jpeg frame: no frame");
    return K4A_RESULT_FAILED;
  }

  const uint8_t* jpeg_frame_buffer = k4a_jpeg_frame.get_buffer();
  jpeg_image->format = "bgra8; jpeg compressed bgr8";
  jpeg_image->data.assign(jpeg_frame_buffer, jpeg_frame_buffer + k4a_jpeg_frame.get_size());
  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::getRbgFrame(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::Image>& rgb_image,
                                       bool rectified = false)
{
  k4a::image k4a_bgra_frame = capture.get_color_image();

  if (!k4a_bgra_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render BGRA frame: no frame");
    return K4A_RESULT_FAILED;
  }

  size_t color_image_size =
      static_cast<size_t>(k4a_bgra_frame.get_width_pixels() * k4a_bgra_frame.get_height_pixels()) * sizeof(BgraPixel);

  if (k4a_bgra_frame.get_size() != color_image_size)
  {
    RCLCPP_WARN(this->get_logger(), "Invalid k4a_bgra_frame returned from K4A");
    return K4A_RESULT_FAILED;
  }

  if (rectified)
  {
    k4a::image k4a_depth_frame = capture.get_depth_image();

    ensureColorToDepth(capture);


    return renderBGRA32ToROS(rgb_image, calibration_data_->transformed_rgb_image_);
  }

  return renderBGRA32ToROS(rgb_image, k4a_bgra_frame);
}

// Helper function that renders any BGRA K4A frame to a ROS ImagePtr. Useful for rendering intermediary frames
// during debugging of image processing functions
k4a_result_t K4AROS2Device::renderBGRA32ToROS(std::shared_ptr<sensor_msgs::msg::Image>& image, k4a::image& source)
{
  if (!image) image = std::make_shared<sensor_msgs::msg::Image>();
  image->width = source.get_width_pixels();
  image->height = source.get_height_pixels();
  image->encoding = sensor_msgs::image_encodings::BGRA8;
  image->is_bigendian = false;
  image->step = image->width * 4;
  image->data.resize(static_cast<size_t>(image->step) * image->height);
  cv::Mat input(image->height, image->width, CV_8UC4, source.get_buffer(), source.get_stride_bytes());
  cv::Mat output(image->height, image->width, CV_8UC4, image->data.data(), image->step);
  input.copyTo(output);
  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::getRgbPointCloudInDepthFrame(const k4a::capture& capture,
                                                         std::shared_ptr<sensor_msgs::msg::PointCloud2> point_cloud)
{
  const k4a::image k4a_depth_frame = capture.get_depth_image();
  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render RGB point cloud: no depth frame");
    return K4A_RESULT_FAILED;
  }

  const k4a::image k4a_bgra_frame = capture.get_color_image();
  if (!k4a_bgra_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render RGB point cloud: no BGRA frame");
    return K4A_RESULT_FAILED;
  }

  // Transform color image into the depth camera frame:
  ensureColorToDepth(capture);

  // Tranform depth image to point cloud
  calibration_data_->k4a_transformation_.depth_image_to_point_cloud(k4a_depth_frame, K4A_CALIBRATION_TYPE_DEPTH,
                                                                   &calibration_data_->point_cloud_image_);

  point_cloud->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->depth_camera_frame_;
  point_cloud->header.stamp = captureTimestampToROS(k4a_depth_frame.get_device_timestamp());
  this->printTimestampDebugMessage("RGB point cloud", point_cloud->header.stamp);

  return fillColorPointCloud(calibration_data_->point_cloud_image_, calibration_data_->transformed_rgb_image_,
                             point_cloud);
}

k4a_result_t K4AROS2Device::getRgbPointCloudInRgbFrame(const k4a::capture& capture,
                                                       std::shared_ptr<sensor_msgs::msg::PointCloud2>  point_cloud)
{
  k4a::image k4a_depth_frame = capture.get_depth_image();
  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render RGB point cloud: no depth frame");
    return K4A_RESULT_FAILED;
  }

  k4a::image k4a_bgra_frame = capture.get_color_image();
  if (!k4a_bgra_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render RGB point cloud: no BGRA frame");
    return K4A_RESULT_FAILED;
  }

  // transform depth image into color camera geometry
  ensureDepthToColor(capture);

  // Tranform depth image to point cloud (note that this is now from the perspective of the color camera)
  calibration_data_->k4a_transformation_.depth_image_to_point_cloud(
      calibration_data_->transformed_depth_image_, K4A_CALIBRATION_TYPE_COLOR, &calibration_data_->point_cloud_image_);

  point_cloud->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->rgb_camera_frame_;
  point_cloud->header.stamp = captureTimestampToROS(k4a_bgra_frame.get_device_timestamp());
  this->printTimestampDebugMessage("RGB point cloud", point_cloud->header.stamp);

  return fillColorPointCloud(calibration_data_->point_cloud_image_, k4a_bgra_frame, point_cloud);
}

k4a_result_t K4AROS2Device::getPointCloud(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::PointCloud2>  point_cloud)
{
  k4a::image k4a_depth_frame = capture.get_depth_image();

  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render point cloud: no depth frame");
    return K4A_RESULT_FAILED;
  }

  point_cloud->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->depth_camera_frame_;
  point_cloud->header.stamp = captureTimestampToROS(k4a_depth_frame.get_device_timestamp());
  this->printTimestampDebugMessage("Point cloud", point_cloud->header.stamp);

  // Tranform depth image to point cloud
  calibration_data_->k4a_transformation_.depth_image_to_point_cloud(k4a_depth_frame, K4A_CALIBRATION_TYPE_DEPTH,
                                                                   &calibration_data_->point_cloud_image_);

  return fillPointCloud(calibration_data_->point_cloud_image_, point_cloud);
}

k4a_result_t K4AROS2Device::fillColorPointCloud(const k4a::image& pointcloud_image, const k4a::image& color_image,
                                                std::shared_ptr<sensor_msgs::msg::PointCloud2>&  point_cloud)
{
  point_cloud->height = pointcloud_image.get_height_pixels();
  point_cloud->width = pointcloud_image.get_width_pixels();
  point_cloud->is_dense = false;
  point_cloud->is_bigendian = false;

  const size_t point_count = pointcloud_image.get_height_pixels() * pointcloud_image.get_width_pixels();
  const size_t pixel_count = color_image.get_size() / sizeof(BgraPixel);
  if (point_count != pixel_count)
  {
    RCLCPP_WARN(this->get_logger(), "Color and depth image sizes do not match!");
    return K4A_RESULT_FAILED;
  }

  sensor_msgs::PointCloud2Modifier pcd_modifier(*point_cloud);
  pcd_modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
  pcd_modifier.resize(point_count);

  sensor_msgs::PointCloud2Iterator<float> iter_x(*point_cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(*point_cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(*point_cloud, "z");

  sensor_msgs::PointCloud2Iterator<uint8_t> iter_r(*point_cloud, "r");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_g(*point_cloud, "g");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_b(*point_cloud, "b");

  const int16_t* point_cloud_buffer = reinterpret_cast<const int16_t*>(pointcloud_image.get_buffer());
  const uint8_t* color_buffer = color_image.get_buffer();

  for (size_t i = 0; i < point_count; i++, ++iter_x, ++iter_y, ++iter_z, ++iter_r, ++iter_g, ++iter_b)
  {
    // Z in image frame:
    float z = static_cast<float>(point_cloud_buffer[3 * i + 2]);
    // Alpha value:
    uint8_t a = color_buffer[4 * i + 3];
    if (z <= 0.0f || a == 0)
    {
      *iter_x = *iter_y = *iter_z = std::numeric_limits<float>::quiet_NaN();
      *iter_r = *iter_g = *iter_b = 0;
    }
    else
    {
      constexpr float kMillimeterToMeter = 1.0 / 1000.0f;
      *iter_x = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 0]);
      *iter_y = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 1]);
      *iter_z = kMillimeterToMeter * z;

      *iter_r = color_buffer[4 * i + 2];
      *iter_g = color_buffer[4 * i + 1];
      *iter_b = color_buffer[4 * i + 0];
    }
  }

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::fillPointCloud(const k4a::image& pointcloud_image,
                                           std::shared_ptr<sensor_msgs::msg::PointCloud2> point_cloud)
{
  point_cloud->height = pointcloud_image.get_height_pixels();
  point_cloud->width = pointcloud_image.get_width_pixels();
  point_cloud->is_dense = false;
  point_cloud->is_bigendian = false;

  const size_t point_count = pointcloud_image.get_height_pixels() * pointcloud_image.get_width_pixels();

  sensor_msgs::PointCloud2Modifier pcd_modifier(*point_cloud);
  pcd_modifier.setPointCloud2FieldsByString(1, "xyz");
  pcd_modifier.resize(point_count);

  sensor_msgs::PointCloud2Iterator<float> iter_x(*point_cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(*point_cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(*point_cloud, "z");

  const int16_t* point_cloud_buffer = reinterpret_cast<const int16_t*>(pointcloud_image.get_buffer());

  for (size_t i = 0; i < point_count; i++, ++iter_x, ++iter_y, ++iter_z)
  {
    float z = static_cast<float>(point_cloud_buffer[3 * i + 2]);

    if (z <= 0.0f)
    {
      *iter_x = *iter_y = *iter_z = std::numeric_limits<float>::quiet_NaN();
    }
    else
    {
      constexpr float kMillimeterToMeter = 1.0 / 1000.0f;
      *iter_x = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 0]);
      *iter_y = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 1]);
      *iter_z = kMillimeterToMeter * z;
    }
  }

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::getImuFrame(const k4a_imu_sample_t& sample, std::shared_ptr<sensor_msgs::msg::Imu> imu_msg)
{
  imu_msg->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->imu_frame_;
  imu_msg->header.stamp = timestampToROS(sample.acc_timestamp_usec);
  this->printTimestampDebugMessage("IMU", imu_msg->header.stamp);

  // The correct convention in ROS is to publish the raw sensor data, in the
  // sensor coordinate frame. Do that here.
  imu_msg->angular_velocity.x = sample.gyro_sample.xyz.x;
  imu_msg->angular_velocity.y = sample.gyro_sample.xyz.y;
  imu_msg->angular_velocity.z = sample.gyro_sample.xyz.z;

  imu_msg->linear_acceleration.x = sample.acc_sample.xyz.x;
  imu_msg->linear_acceleration.y = sample.acc_sample.xyz.y;
  imu_msg->linear_acceleration.z = sample.acc_sample.xyz.z;

  // Disable the orientation component of the IMU message since it's invalid
  imu_msg->orientation_covariance[0] = -1.0;

  return K4A_RESULT_SUCCEEDED;
}


void K4AROS2Device::framePublisherThread()
{
  rclcpp::WallRate playback_rate(get_parameter("fps").as_int());
  while (running_ && rclcpp::ok())
  {
    k4a::capture capture;
    uint64_t generation = 0;
    if (k4a_device_)
    {
      CapturePacket packet;
      if (!pending_capture_.pop(packet, std::chrono::milliseconds(100))) continue;
      capture = std::move(packet.capture);
      generation = packet.generation;
      active_capture_offset_ns_ = packet.offset_ns;
      if (recovering_) continue;
    }
    else
    {
      std::lock_guard<std::mutex> guard(k4a_playback_handle_mutex_);
      if (!k4a_playback_handle_.get_next_capture(&capture))
      {
        if (!get_parameter("recording_loop_enabled").as_bool())
        {
          RCLCPP_INFO(get_logger(), "Recording reached end of file");
          running_ = false;
          rclcpp::shutdown();
          return;
        }
        k4a_playback_handle_.seek_timestamp(std::chrono::microseconds(0), K4A_PLAYBACK_SEEK_BEGIN);
        if (!k4a_playback_handle_.get_next_capture(&capture))
          throw std::runtime_error("Recording contains no captures");
        imu_stream_end_of_file_ = false;
        last_imu_time_usec_ = 0;
        timestamp_ready_ = false;
      }
      last_capture_time_usec_ = getCaptureTimestamp(capture).count();
      if (!timestamp_ready_)
      {
        timestamp_offset_ns_ = now().nanoseconds() - getCaptureTimestamp(capture).count() * 1000;
        timestamp_ready_ = true;
      }
      active_capture_offset_ns_ = timestamp_offset_ns_.load();
    }

    const auto started = std::chrono::steady_clock::now();
    try { processCapture(std::move(capture), generation); }
    catch (const std::exception& e)
    {
      ++processing_errors_;
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Frame processing failed: %s", e.what());
    }
    last_processing_us_ = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - started).count();
    // Live capture is paced by the device, never by an additional ROS rate sleep.
    if (k4a_playback_handle_) playback_rate.sleep();
  }
}

using RGBDFrame =
    azure_kinect_ros2_driver_codex::msg::RGBDFrame;

static void cropImage(
    sensor_msgs::msg::Image& image,
    uint32_t x,
    uint32_t y,
    uint32_t width,
    uint32_t height)
{
    if (x + width > image.width ||
        y + height > image.height)
        throw std::runtime_error("Crop exceeds image bounds");

    if (image.width == 0 ||
        image.step == 0 ||
        image.step % image.width != 0)
        throw std::runtime_error("Unsupported image stride");

    const size_t bytes_per_pixel =
        image.step / image.width;

    const size_t cropped_step =
        static_cast<size_t>(width) * bytes_per_pixel;

    std::vector<uint8_t> cropped(
        cropped_step * height);

    for (uint32_t row = 0; row < height; ++row)
    {
        const size_t src_offset =
            static_cast<size_t>(y + row) * image.step +
            static_cast<size_t>(x) * bytes_per_pixel;

        std::memcpy(
            cropped.data() + row * cropped_step,
            image.data.data() + src_offset,
            cropped_step);
    }

    image.data = std::move(cropped);
    image.width = width;
    image.height = height;
    image.step = static_cast<uint32_t>(cropped_step);
}

static void cropRGBDFrame(
    RGBDFrame& frame,
    uint32_t crop_width,
    uint32_t crop_height)
{
    auto& rgb = frame.rgb;
    auto& depth = frame.depth;

    if (rgb.width != depth.width ||
        rgb.height != depth.height)
        throw std::runtime_error(
            "RGB and depth dimensions differ");

    if (crop_width == 0 || crop_height == 0 ||
        crop_width > rgb.width ||
        crop_height > rgb.height)
        throw std::runtime_error(
            "Invalid RGBD crop dimensions");

    const uint32_t x =
        (rgb.width - crop_width) / 2;

    const uint32_t y =
        (rgb.height - crop_height) / 2;

    cropImage(rgb, x, y, crop_width, crop_height);
    cropImage(depth, x, y, crop_width, crop_height);

    auto& info = frame.camera_info;

    // Standalone cropped-image calibration:
    // Preserve focal lengths, shift principal points.
    info.k[2] -= x;
    info.k[5] -= y;

    info.p[2] -= x;
    info.p[6] -= y;

    info.width = crop_width;
    info.height = crop_height;

    info.roi.x_offset = 0;
    info.roi.y_offset = 0;
    info.roi.width = 0;
    info.roi.height = 0;
    info.roi.do_rectify = false;

    info.binning_x = 0;
    info.binning_y = 0;
}



void K4AROS2Device::processCapture(k4a::capture capture, uint64_t generation)
{
  depth_to_color_ready_ = false;
  color_to_depth_ready_ = false;
  auto depth = capture.get_depth_image();
  auto color = capture.get_color_image();
  auto ir = capture.get_ir_image();
  auto reference = depth ? depth : (ir ? ir : color);
  if (!reference) return;
  const auto fresh = [&] {
    if (!k4a_device_) return true;
    if (!running_ || recovering_ || stream_generation_.load() != generation) return false;
    const auto age = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch() - reference.get_system_timestamp()).count();
    last_frame_age_us_ = age;
    return max_capture_age_ms_ == 0 || age <= static_cast<int64_t>(max_capture_age_ms_) * 1000;
  };
  if (!fresh()) { 
    ++stale_captures_; 
    return; 
  }

  // Snapshot graph demand once per processed capture, including all image transports.
  const bool want_depth = depth_enabled_ && depth && depth_raw_publisher_.getNumSubscribers() > 0;
  const bool want_ir = depth_enabled_ && ir && ir_raw_publisher_.getNumSubscribers() > 0;
  const bool want_depth_rect = depth && color_enabled_ && depth_rect_publisher_.getNumSubscribers() > 0;
  std::shared_ptr<RGBDFrame> pair;
  if (depth && color && depth_enabled_ && color_enabled_ && rgbd_publisher_->get_subscription_count() > 0)
  {
    pair = rgbd_pool_.acquire();
    if (!pair) ++message_pool_drops_;
  }
  const bool want_rgb = color_enabled_ && color_format_ == "bgra" &&
      (native_color_transport_ ? native_rgb_publisher_->get_subscription_count() > 0 : rgb_raw_publisher_.getNumSubscribers() > 0);
  const bool want_rgb_rect = depth && color_enabled_ && color_format_ == "bgra" && rgb_rect_publisher_.getNumSubscribers() > 0;
  const bool want_cloud = depth && process_cloud_ && pointcloud_publisher_->get_subscription_count() > 0;
  const auto check = [](k4a_result_t result) {
    if (result != K4A_RESULT_SUCCEEDED) throw std::runtime_error("Image/point cloud conversion failed");
  };
  const auto emit_image = [&](ImageSlot slot, image_transport::CameraPublisher& publisher,
                              const k4a::image& source, bool color_geometry, const auto& render,
                              std::shared_ptr<sensor_msgs::msg::Image> prepared = {}) {
    if (!fresh()) { ++stale_captures_; return; }
    auto image = prepared ? std::move(prepared) : image_pools_[slot].acquire();
    auto info = info_pools_[slot].acquire();
    if (!image || !info) { ++message_pool_drops_; return; }
    check(render(image));
    if (!fresh()) { ++stale_captures_; return; }
    if (info->width == 0) *info = color_geometry ? *rgb_raw_camerainfo_msg_ : *depth_raw_camerainfo_msg_;
    image->header.frame_id = info->header.frame_id;
    image->header.stamp = captureTimestampToROS(source.get_device_timestamp());
    info->header.stamp = image->header.stamp;
    if (slot == RGB_RAW && native_color_transport_) native_rgb_publisher_->publish(*image);
    else publisher.publish(image, info);
  };
  const auto emit_cloud = [&] {
    if (!fresh()) { ++stale_captures_; return; }
    auto cloud = cloud_pool_.acquire();
    if (!cloud) { ++message_pool_drops_; return; }
    if (!rgb_cloud_) check(getPointCloud(capture, cloud));
    else check(cloud_in_depth_ ? getRgbPointCloudInDepthFrame(capture, cloud) : getRgbPointCloudInRgbFrame(capture, cloud));
    if (fresh()) pointcloud_publisher_->publish(*cloud);
    else ++stale_captures_;
  };

  if (want_depth)
    emit_image(DEPTH_RAW, depth_raw_publisher_, depth, false, [&](auto& image) { return getDepthFrame(capture, image); });
  if (want_cloud && !rgb_cloud_) emit_cloud();
  if (want_ir)
    emit_image(IR_RAW, ir_raw_publisher_, ir, false, [&](auto& image) { return getIrFrame(capture, image); });
  if (pair)
  {
    // Aliasing shared pointers let legacy publishers share the prepared pixels
    // and keep the entire pooled frame alive while they hold either image.
    auto registered = std::shared_ptr<sensor_msgs::msg::Image>(pair, &pair->depth);
    check(getDepthFrame(capture, registered, true));
    registered->header.frame_id = rgb_raw_camerainfo_msg_->header.frame_id;
    registered->header.stamp = captureTimestampToROS(depth.get_device_timestamp());
    if (want_depth_rect)
      emit_image(DEPTH_RECT, depth_rect_publisher_, depth, true,
                 [](auto&) { return K4A_RESULT_SUCCEEDED; }, registered);
  }
  else if (want_depth_rect)
    emit_image(DEPTH_RECT, depth_rect_publisher_, depth, true, [&](auto& image) { return getDepthFrame(capture, image, true); });

  if (color_enabled_ && color && fresh())
  {
    // Forward the original camera JPEG before any optional pixel decoding.
    const auto jpeg_publisher = native_color_transport_ ? native_mjpeg_publisher_ : rgb_jpeg_publisher_;
    const auto info_publisher = native_color_transport_ ? native_rgb_info_publisher_ : rgb_cam_info_jpeg_publisher_;
    if (jpeg_publisher && color.get_format() == K4A_IMAGE_FORMAT_COLOR_MJPG &&
        jpeg_publisher->get_subscription_count() > 0)
    {
      auto image = jpeg_pool_.acquire();
      if (!image) ++message_pool_drops_;
      else
      {
        check(getJpegRgbFrame(capture, image));
        image->header.frame_id = rgb_raw_camerainfo_msg_->header.frame_id;
        image->header.stamp = captureTimestampToROS(color.get_device_timestamp());
        if (fresh()) { jpeg_publisher->publish(*image); ++native_jpeg_frames_; }
        else ++stale_captures_;
      }
    }
    // CameraInfo-only consumers do not trigger color decoding in native mode.
    if (info_publisher && info_publisher->get_subscription_count() > 0)
    {
      auto info = info_pools_[RGB_RAW].acquire();
      if (!info) ++message_pool_drops_;
      else
      {
        if (info->width == 0) *info = *rgb_raw_camerainfo_msg_;
        info->header.stamp = captureTimestampToROS(color.get_device_timestamp());
        if (fresh()) info_publisher->publish(*info);
      }
    }
    const bool other_color_pixels = want_rgb_rect || (want_cloud && rgb_cloud_);
    if ((pair || (color_format_ == "bgra" && (want_rgb || other_color_pixels))) && fresh())
    {
      std::shared_ptr<sensor_msgs::msg::Image> raw;
      if (pair) raw = std::shared_ptr<sensor_msgs::msg::Image>(pair, &pair->rgb);
      else if (want_rgb) raw = image_pools_[RGB_RAW].acquire();
      if (want_rgb && !raw) ++message_pool_drops_;
      const bool direct = raw && color.get_format() == K4A_IMAGE_FORMAT_COLOR_MJPG;
      if (pair && direct && !jpeg_decoder_)
        jpeg_decoder_ = std::make_unique<azure_kinect_ros2_driver_codex::MjpegDecoder>();
      if ((raw || other_color_pixels) && decodeColor(capture, raw))
      {
        color = capture.get_color_image();
        if (raw && !direct) check(getRbgFrame(capture, raw));
        if (pair)
        {

          pair->header.frame_id = rgb_raw_camerainfo_msg_->header.frame_id;
          pair->header.stamp = captureTimestampToROS(color.get_device_timestamp());
          pair->rgb.header = pair->header;
          // Pooled messages already contain cropped intrinsics. Restore the
          // full-image calibration before each crop, then stamp this exposure.
          pair->camera_info = *rgb_raw_camerainfo_msg_;
          pair->camera_info.header = pair->header;
          cropRGBDFrame(*pair, 640,360);
          

          if (fresh())
          {
              ++rgbd_publish_attempts_;

              const auto publish_start =
                  std::chrono::steady_clock::now();

              try
              {
                  rgbd_publisher_->publish(*pair);

                  const auto elapsed_us =
                      std::chrono::duration_cast<
                          std::chrono::microseconds>(
                          std::chrono::steady_clock::now() -
                          publish_start).count();

                  ++rgbd_publish_returns_;
                  last_rgbd_publish_us_.store(elapsed_us);

                  // Track the maximum publish duration.
                  int64_t previous =
                      max_rgbd_publish_us_.load();

                  while (elapsed_us > previous &&
                        !max_rgbd_publish_us_.compare_exchange_weak(
                            previous, elapsed_us))
                  {
                  }
              }
              catch (const std::exception& e)
              {
                  ++rgbd_publish_errors_;

                  RCLCPP_ERROR(
                      get_logger(),
                      "RGBD publish failed: %s",
                      e.what());

                  throw;
              }
          }
          else
          {
              ++stale_captures_;
          }
        }

        if (want_rgb && raw)
          emit_image(RGB_RAW, rgb_raw_publisher_, color, true,
              [](auto&) { return K4A_RESULT_SUCCEEDED; }, raw);
        if (want_rgb_rect)
          emit_image(RGB_RECT, rgb_rect_publisher_, color, false,
              [&](auto& image) { return getRbgFrame(capture, image, true); });
        if (want_cloud && rgb_cloud_) emit_cloud();
      }
    }
  }
  last_processed_steady_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

k4a_imu_sample_t K4AROS2Device::computeMeanIMUSample(const std::vector<k4a_imu_sample_t>& samples)
{
  // Compute mean sample
  // Using double-precision version of imu sample struct to avoid overflow
  k4a_imu_accumulator_t mean;
  for (auto imu_sample : samples)
  {
    mean += imu_sample;
  }
  float num_samples = samples.size();
  mean /= num_samples;

  // Convert to floating point
  k4a_imu_sample_t mean_float;
  mean.to_float(mean_float);
  // Use most timestamp of most recent sample
  mean_float.acc_timestamp_usec = samples.back().acc_timestamp_usec;
  mean_float.gyro_timestamp_usec = samples.back().gyro_timestamp_usec;

  return mean_float;
}


void K4AROS2Device::imuPublisherThread()
{
  rclcpp::WallRate loop_rate(300);
  const auto target_count = static_cast<size_t>(IMU_MAX_RATE / get_parameter("imu_rate_target").as_int());
  std::vector<k4a_imu_sample_t> samples;
  samples.reserve(target_count);
  uint64_t generation = stream_generation_.load();
  while (running_ && rclcpp::ok())
  {
    if (recovering_ || stream_restart_requested_)
    {
      samples.clear();
      loop_rate.sleep();
      continue;
    }
    // Bound work per iteration so shutdown is checked even under sustained load.
    for (unsigned int i = 0; i < 128 && running_ && rclcpp::ok(); ++i)
    {
      k4a_imu_sample_t sample;
      bool read = false;
      if (k4a_device_)
      {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        if (recovering_ || !imu_started_) break;
        if (generation != stream_generation_.load())
        {
          samples.clear();
          generation = stream_generation_.load();
        }
        try { read = k4a_device_.get_imu_sample(&sample, std::chrono::milliseconds(0)); }
        catch (const k4a::error& e)
        {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "IMU read failed: %s", e.what());
          stream_restart_requested_ = true;
          samples.clear();
          break;
        }
      }
      else
      {
        std::lock_guard<std::mutex> lock(k4a_playback_handle_mutex_);
        if (last_imu_time_usec_ > static_cast<uint64_t>(last_capture_time_usec_.load()) || imu_stream_end_of_file_) break;
        read = k4a_playback_handle_.get_next_imu_sample(&sample);
        if (!read) imu_stream_end_of_file_ = true;
        else last_imu_time_usec_ = sample.acc_timestamp_usec;
      }
      if (!read) break;
      // Always drain the SDK queue, but avoid constructing unused ROS messages.
      if (!timestamp_ready_ || imu_orientation_publisher_->get_subscription_count() == 0)
      {
        samples.clear();
        continue;
      }
      samples.push_back(sample);
      if (samples.size() < target_count) continue;
      auto msg = std::make_shared<sensor_msgs::msg::Imu>();
      const auto result = getImuFrame(target_count > 1 ? computeMeanIMUSample(samples) : sample, msg);
      samples.clear();
      if (result != K4A_RESULT_SUCCEEDED) throw std::runtime_error("IMU conversion failed");
      if (!k4a_device_ || (!recovering_ && generation == stream_generation_.load()))
        imu_orientation_publisher_->publish(*msg);
    }
    loop_rate.sleep();
  }
}

void K4AROS2Device::publishDiagnostics()
{
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  Status status;
  status.name = std::string(get_fully_qualified_name()) + "/capture";
  status.hardware_id = "azure_kinect";
  const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  const auto capture_ns = last_capture_steady_ns_.load();
  const auto processed_ns = last_processed_steady_ns_.load();
  const auto decodes = decode_errors_.load();
  const auto processing = processing_errors_.load();
  const auto stale = stale_captures_.load();
  status.level = Status::OK;
  status.message = "Capture and processing active";
  if (failed_ || !running_)
  {
    status.level = Status::ERROR;
    status.message = "Sensor stopped; restart node after checking device/USB";
  }
  else if (recovering_)
  {
    status.level = Status::WARN;
    status.message = "Recovering camera streams; sensor data unavailable";
  }
  else if (k4a_device_ && (capture_ns == 0 || processed_ns == 0 ||
           now_ns - capture_ns > static_cast<int64_t>(capture_timeout_ms_) * 1000000 ||
           now_ns - processed_ns > static_cast<int64_t>(capture_timeout_ms_) * 1000000))
  {
    status.level = Status::ERROR;
    status.message = "No recent capture or completed processing cycle";
  }
  else if (decodes != previous_decode_errors_ || processing != previous_processing_errors_ ||
           stale != previous_stale_captures_)
  {
    status.level = Status::WARN;
    status.message = "Color decode, conversion, or stale-output drops in last interval";
  }
  previous_decode_errors_ = decodes;
  previous_processing_errors_ = processing;
  previous_stale_captures_ = stale;
  const auto add = [&](const char* key, int64_t value) {
    diagnostic_msgs::msg::KeyValue entry;
    entry.key = key;
    entry.value = std::to_string(value);
    status.values.push_back(std::move(entry));
  };
  add("timestamp_offset_ns", timestamp_offset_ns_.load());
  add("timestamp_device_resets", timestamp_device_resets_.load());
  add("timestamp_ros_clock_jumps", timestamp_ros_clock_jumps_.load());
  add("timestamp_rejected_samples", timestamp_rejected_samples_.load());
  add("timestamp_arrival_residual_us", arrival_residual_ns_.load() / 1000);
  add("message_pool_drops", message_pool_drops_.load());
  add("direct_color_decodes", direct_color_decodes_.load());
  add("native_jpeg_frames", native_jpeg_frames_.load());
  add("captures_received", captures_received_.load());
  add("pending_captures_replaced", captures_replaced_.load());
  add("rgbd_publish_attempts",
      rgbd_publish_attempts_.load());

  add("rgbd_publish_returns",
      rgbd_publish_returns_.load());

  add("rgbd_publish_errors",
      rgbd_publish_errors_.load());

  add("last_rgbd_publish_us",
      last_rgbd_publish_us_.load());

  add("max_rgbd_publish_us",
      max_rgbd_publish_us_.load());
  add("stale_output_drops", stale);
  add("capture_errors", capture_errors_.load());
  add("color_decode_errors", decodes);
  add("processing_errors", processing);
  add("stream_restarts", stream_restarts_.load());
  add("last_processing_us", last_processing_us_.load());
  add("last_checked_frame_age_us", last_frame_age_us_.load());
  add("ms_since_last_capture", capture_ns ? (now_ns - capture_ns) / 1000000 : -1);
  add("ms_since_last_processed_capture", processed_ns ? (now_ns - processed_ns) / 1000000 : -1);
  msg.status.push_back(std::move(status));
  diagnostics_publisher_->publish(msg);
}

std::chrono::microseconds K4AROS2Device::getCaptureTimestamp(const k4a::capture& capture)
{
  // Captures don't actually have timestamps, images do, so we have to look at all the images
  // associated with the capture.  We just return the first one we get back.
  //
  // We check the IR capture instead of the depth capture because if the depth camera is started
  // in passive IR mode, it only has an IR image (i.e. no depth image), but there is no mode
  // where a capture will have a depth image but not an IR image.
  //
  const auto irImage = capture.get_ir_image();
  if (irImage != nullptr)
  {
    return irImage.get_device_timestamp();
  }

  const auto colorImage = capture.get_color_image();
  if (colorImage != nullptr)
  {
    return colorImage.get_device_timestamp();
  }

  return std::chrono::microseconds::zero();
}

// Acquisition publishes an atomic mapping for IMU; no per-message clock reads,
// locks, or opportunistic initialization from a delayed IMU sample.
rclcpp::Time K4AROS2Device::timestampToROS(const std::chrono::microseconds& timestamp)
{
  return rclcpp::Time(timestamp.count() * 1000 + timestamp_offset_ns_.load(), RCL_ROS_TIME);
}

rclcpp::Time K4AROS2Device::timestampToROS(const uint64_t& timestamp)
{
  return timestampToROS(std::chrono::microseconds(timestamp));
}

rclcpp::Time K4AROS2Device::captureTimestampToROS(const std::chrono::microseconds& timestamp)
{
  return rclcpp::Time(timestamp.count() * 1000 + active_capture_offset_ns_, RCL_ROS_TIME);
}

void K4AROS2Device::printTimestampDebugMessage(const std::string& name, const rclcpp::Time& timestamp)
{
  if (!rcutils_logging_logger_is_enabled_for(get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG)) return;
  std::lock_guard<std::mutex> lock(debug_mutex_);

  rclcpp::Time now(this->now(), RCL_ROS_TIME);
  rclcpp::Duration lag = now - timestamp;

  auto it = map_min_max_.find(name);
  if (it == map_min_max_.end())
  {
    map_min_max_.insert(std::make_pair(name, std::make_pair(lag, lag)));
    it = map_min_max_.find(name);
  }
  else
  {
    auto& min_lag = it->second.first;
    auto& max_lag = it->second.second;
    if (lag < min_lag)
    {
      min_lag = lag;
    }
    if (lag > max_lag)
    {
      max_lag = lag;
    }
  }

  RCLCPP_DEBUG_STREAM(this->get_logger(), name << " timestamp lags node Time::now() by\n"
                        << std::setw(23) << lag.seconds() * 1000.0 << " ms. "
                        << "The lag ranges from " << it->second.first.seconds() * 1000.0 << "ms"
                        << " to " << it->second.second.seconds() * 1000.0 << "ms.");
}
