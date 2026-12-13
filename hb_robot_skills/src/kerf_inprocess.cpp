#include <Python.h>
#include "hb_robot_skills/kerf_inprocess.hpp"
#include "hb_robot_skills/kerf_support_join.hpp"
#include "hb_robot_skills/inspection_output_queue.hpp"
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/serialization.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/version.hpp>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <stdexcept>

namespace hb_robot_skills {
namespace {
struct PyRef {
  PyObject* p=nullptr;
  explicit PyRef(PyObject* value=nullptr):p(value) {}
  ~PyRef(){Py_XDECREF(p);}
  PyRef(const PyRef&)=delete;PyRef& operator=(const PyRef&)=delete;
};
struct Gil {PyGILState_STATE state=PyGILState_Ensure();~Gil(){PyGILState_Release(state);}};
std::string pythonError() {
  PyObject *type=nullptr,*value=nullptr,*trace=nullptr;
  PyErr_Fetch(&type,&value,&trace);PyErr_NormalizeException(&type,&value,&trace);
  PyRef t(type),v(value),tb(trace),s(value?PyObject_Str(value):nullptr);
  const char* text=s.p?PyUnicode_AsUTF8(s.p):nullptr;
  return text?text:"Python inference failed without an exception message";
}
template<class Message> PyObject* bytes(const Message& message) {
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<Message>().serialize_message(&message,&serialized);
  const auto& raw=serialized.get_rcl_serialized_message();
  return PyBytes_FromStringAndSize(reinterpret_cast<const char*>(raw.buffer),raw.buffer_length);
}
rclcpp::SerializedMessage serialized(PyObject* value) {
  if(!PyBytes_Check(value)) throw std::runtime_error("Kerf inference returned non-bytes message");
  const auto size=static_cast<size_t>(PyBytes_Size(value));
  rclcpp::SerializedMessage out(size);auto& raw=out.get_rcl_serialized_message();
  std::memcpy(raw.buffer,PyBytes_AsString(value),size);raw.buffer_length=size;return out;
}
}

struct KerfInProcess::Impl {
  explicit Impl(rclcpp::Node& node):logger(node.get_logger()),outputs(logger) {
    const auto config=node.declare_parameter<std::string>("kerf_identification_config",
        ament_index_cpp::get_package_share_directory("hb_robot_skills")+"/config/kerf_identification.yaml");
    const auto module_path=node.declare_parameter<std::string>("kerf_inference_module_path",
        ament_index_cpp::get_package_prefix("hb_robot_skills")+"/lib/hb_robot_skills");
    const auto opencv_path=node.declare_parameter<std::string>("kerf_opencv_python_path", "");
    static std::once_flag runtime;
    std::call_once(runtime,[]{
      // No rclpy.init(): this interpreter has no ROS context or executor.
      if(!Py_IsInitialized()) {Py_Initialize();PyEval_SaveThread();}
    });
    Gil gil;
    PyRef path(PyUnicode_FromString(module_path.c_str()));
    if(PyList_Insert(PySys_GetObject("path"),0,path.p)!=0) throw std::runtime_error(pythonError());
    const auto opencv_runtime=cv::getVersionString();
    if(opencv_runtime!=CV_VERSION)
      throw std::runtime_error("OpenCV C++ header/runtime mismatch: headers="+std::string(CV_VERSION)+
          " runtime="+opencv_runtime);
    // Pin before importing the engine (which imports cv2). Checking after that
    // import would be too late: initialization already calls native routines.
    PyRef bootstrap(PyImport_ImportModule("kerf_opencv_runtime"));
    PyRef checked(bootstrap.p ? PyObject_CallMethod(bootstrap.p,"configure","ss",
        opencv_runtime.c_str(),opencv_path.c_str()) : nullptr);
    if(!checked.p) {
      const auto error=pythonError();
      RCLCPP_FATAL(logger,"[KERF OPENCV] startup rejected: %s",error.c_str());
      throw std::runtime_error("Local kerf OpenCV startup check: "+error);
    }
    if(!PyTuple_Check(checked.p) || PyTuple_Size(checked.p)!=2)
      throw std::runtime_error("Invalid OpenCV startup check response");
    const char* python_version=PyUnicode_AsUTF8(PyTuple_GetItem(checked.p,0));
    const char* binding=PyUnicode_AsUTF8(PyTuple_GetItem(checked.p,1));
    if(!python_version || !binding) throw std::runtime_error(pythonError());
    RCLCPP_INFO(logger,"[KERF OPENCV] cpp=%s python=%s binding=%s overlay_clip_check=passed scope=inspect_cut_only",
        opencv_runtime.c_str(),python_version,binding);
    PyRef module(PyImport_ImportModule("kerf_inprocess"));
    if(!module.p) throw std::runtime_error("Loading local kerf inference: "+pythonError());
    PyRef cls(PyObject_GetAttrString(module.p,"InProcessKerf"));
    PyRef cfg(PyUnicode_FromString(config.c_str()));
    const double inboard=node.has_parameter("flange_lead_in_m") ? node.get_parameter("flange_lead_in_m").as_double() : node.declare_parameter<double>("flange_lead_in_m",.008);
    PyRef edge(PyFloat_FromDouble(inboard));
    const double retry=node.has_parameter("flange_retry_extra_inboard_m") ? node.get_parameter("flange_retry_extra_inboard_m").as_double() : node.declare_parameter<double>("flange_retry_extra_inboard_m",.001);
    PyRef extra(PyFloat_FromDouble(retry));
    engine=cls.p?PyObject_CallFunctionObjArgs(cls.p,cfg.p,edge.p,extra.p,nullptr):nullptr;
    RCLCPP_INFO(logger,"[KERF REENTRY INPUT] extra_inboard_m=%.6f source=shared_launch_parameter live_watchdogs=unchanged",retry);
    RCLCPP_INFO(logger,"[KERF REGION INPUT] flange_lead_in_m=%.6f source=shared_launch_parameter",inboard);
    if(!engine) throw std::runtime_error("Initializing local kerf inference: "+pythonError());
    const auto qos=rclcpp::QoS(1).best_effort().transient_local();
    auto add=[&](const std::string& name,const std::string& topic,const std::string& type){
      publishers[topic]=node.create_generic_publisher(topic,type,qos);names[topic]=name;
    };
    add("result_pub","/kerf_identification/result","hb_robot_interfaces/msg/KerfIdentification");
    add("overlay_pub","/kerf_identification/pixel_overlay/compressed","sensor_msgs/msg/CompressedImage");
    add("main_overlay_pub","/inspect_cut_server/diagnostics/pixel_overlay/compressed","sensor_msgs/msg/CompressedImage");
    add("marker_pub","/inspect_cut_server/diagnostics/bins","visualization_msgs/msg/MarkerArray");
    add("strip_pub","/kerf_identification/strip/compressed","sensor_msgs/msg/CompressedImage");
    add("depth_pub","/inspect_cut_server/diagnostics/depth_residual/compressed","sensor_msgs/msg/CompressedImage");
    add("info_pub","/kerf_identification/camera_info","sensor_msgs/msg/CameraInfo");
    RCLCPP_INFO(logger,"[KERF INFERENCE] owner=inspect_cut_server transport=in_process config=%s; diagnostic DDS is output-only",
        config.c_str());
  }
  ~Impl(){Gil gil;Py_XDECREF(engine);}

  std::vector<Result> call(const char* operation,PyObject* payload) {
    // Caller owns the GIL. Callback only appends shared pointers under mutex.
    std::deque<hb_robot_interfaces::msg::KerfProcessHistory::ConstSharedPtr> batch;
    {std::lock_guard<std::mutex> lock(mutex);batch.swap(histories);}
    PyRef pending(PyList_New(0)),enabled(PyList_New(0));
    for(const auto& message:batch) {PyRef item(bytes(*message));PyList_Append(pending.p,item.p);}
    for(const auto& entry:publishers) if(entry.second->get_subscription_count()) {
      PyRef name(PyUnicode_FromString(names.at(entry.first).c_str()));PyList_Append(enabled.p,name.p);
    }
    PyRef response(PyObject_CallMethod(engine,"call","sOOO",operation,payload,pending.p,enabled.p));
    if(!response.p) throw std::runtime_error(std::string("Local kerf ")+operation+": "+pythonError());
    if(!PyTuple_Check(response.p)||PyTuple_Size(response.p)!=3) throw std::runtime_error("Invalid local inference response");
    std::vector<Result> results;
    auto result_list=PyTuple_GetItem(response.p,0);
    for(Py_ssize_t i=0;i<PyList_Size(result_list);++i) {
      auto data=serialized(PyList_GetItem(result_list,i));Result result;
      rclcpp::Serialization<Result>().deserialize_message(&data,&result);results.push_back(std::move(result));
    }
    auto messages=PyTuple_GetItem(response.p,1);
    for(Py_ssize_t i=0;i<PyList_Size(messages);++i) {
      auto item=PyList_GetItem(messages,i);const char* topic=PyUnicode_AsUTF8(PyTuple_GetItem(item,0));
      if(!topic||!publishers.count(topic)) continue;
      auto pub=publishers.at(topic);
      auto data=std::make_shared<rclcpp::SerializedMessage>(serialized(PyTuple_GetItem(item,1)));
      outputs.post(topic,[pub,data]{pub->publish(*data);});
    }
    auto logs=PyTuple_GetItem(response.p,2);
    for(Py_ssize_t i=0;i<PyList_Size(logs);++i) {
      auto item=PyList_GetItem(logs,i);
      const char* level=PyUnicode_AsUTF8(PyTuple_GetItem(item,0));
      const char* text=PyUnicode_AsUTF8(PyTuple_GetItem(item,1));
      if(text) {if(level&&std::strcmp(level,"warning")==0) RCLCPP_WARN(logger,"%s",text);else RCLCPP_INFO(logger,"%s",text);}
    }
    return results;
  }
  rclcpp::Logger logger;
  PyObject* engine=nullptr;
  std::mutex mutex;
  std::deque<hb_robot_interfaces::msg::KerfProcessHistory::ConstSharedPtr> histories;
  std::map<std::string,rclcpp::GenericPublisher::SharedPtr> publishers;
  std::map<std::string,std::string> names;
  InspectionOutputQueue outputs;
};

KerfInProcess::KerfInProcess(rclcpp::Node& node):impl_(std::make_unique<Impl>(node)) {}
KerfInProcess::~KerfInProcess()=default;
void KerfInProcess::history(hb_robot_interfaces::msg::KerfProcessHistory::ConstSharedPtr message) {
  if(message->samples.size()>2400) return;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->histories.push_back(std::move(message));while(impl_->histories.size()>64) impl_->histories.pop_front();
}
KerfInProcess::Result KerfInProcess::observe(const hb_robot_interfaces::msg::KerfObservation& observation) {
  Gil gil;PyRef data(bytes(observation));
  for(auto& result:impl_->call("observation",data.p)) if(kerfObservationProcessed(result,observation)) return result;
  throw std::runtime_error("Local kerf inference returned no matching exposure result");
}
std::vector<KerfInProcess::Result> KerfInProcess::laser(const hb_robot_interfaces::msg::KerfLaserProfile& profile) {
  Gil gil;PyRef data(bytes(profile));return impl_->call("laser",data.p);
}
std::vector<KerfInProcess::Result> KerfInProcess::refresh() {
  Gil gil;return impl_->call("refresh",Py_None);
}
}
