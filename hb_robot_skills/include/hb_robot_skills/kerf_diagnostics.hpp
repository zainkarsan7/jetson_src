#pragma once
#include "hb_robot_skills/kerf_depth_profile.hpp"
#include "hb_robot_skills/kerf_projection.hpp"
#include "hb_robot_skills/inspection_output_queue.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <cctype>
#include <array>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace hb_robot_skills {
struct KerfFrameDiagnostics {
  std::vector<KerfRayTrace> rays, dense;
  std::array<size_t,14> dense_reasons{};
  size_t dense_seen=0, limit=6000;
  void addDense(const KerfRayTrace& ray) {
    ++dense_seen;++dense_reasons[static_cast<size_t>(ray.reason)];
    if(dense.size()<limit) {dense.push_back(ray);return;}
    // Deterministic reservoir: retain a bounded spatial sample across the ROI,
    // rather than displaying only its first image rows. Counts are untruncated.
    uint64_t h=dense_seen+0x9e3779b97f4a7c15ULL;
    h=(h^(h>>30))*0xbf58476d1ce4e5b9ULL;h=(h^(h>>27))*0x94d049bb133111ebULL;h^=h>>31;
    const size_t index=h%dense_seen;
    if(index<limit) dense[index]=ray;
  }
};
inline bool diagnosticMeasured(const KerfRayTrace& r) {
  return r.direction_valid && std::isfinite(r.measured) && r.measured>0;
}
inline uint32_t kerfCategoryColor(const KerfRayTrace& r) {
  if(r.kind==RayEvidence::MATERIAL) return 0xef4444; // red
  if(r.kind==RayEvidence::OPEN) return 0x22c55e;     // green
  if(r.reason==KerfRayReason::OUTSIDE_SLIT) return 0x8b5cf6; // violet
  if(r.reason==KerfRayReason::INVALID_DEPTH) return 0xff00ff;
  if(r.reason==KerfRayReason::BEFORE_MODEL) return 0x00bfff;
  if(r.reason==KerfRayReason::BOUNDARY_UNCERTAIN) return 0xfacc15;
  return 0x808080; // excluded by model/feature/FOV
}
inline uint32_t kerfBinColor(int bin) {
  if(bin<0) return 0x606060;
  const double h=std::fmod(bin*0.61803398875,1.0)*6.0;
  const double x=1.0-std::abs(std::fmod(h,2.0)-1.0);
  double r=0,g=0,b=0;
  if(h<1) {r=1;g=x;} else if(h<2) {r=x;g=1;} else if(h<3) {g=1;b=x;}
  else if(h<4) {g=x;b=1;} else if(h<5) {r=x;b=1;} else {r=1;b=x;}
  return (uint32_t(255*r)<<16)|(uint32_t(255*g)<<8)|uint32_t(255*b);
}
// XYZ is a measured point where possible. Missing returns use the model target
// only as a diagnostic glyph (role=1); they are never fabricated measurements.
inline sensor_msgs::msg::PointCloud2 kerfDiagnosticCloud(const std::vector<KerfRayTrace>& rays,
    const Eigen::Isometry3d& world_from_cut,const std_msgs::msg::Header& header,
    double uncertainty,bool by_bin,bool dense) {
  sensor_msgs::msg::PointCloud2 out;out.header=header;out.height=1;out.is_dense=false;
  const std::vector<std::string> names={"x","y","z","rgb","bin_id","s","classification",
      "reason","within_kerf","measured_valid","range_m","entry_m","exit_m","uncertainty_m","role","retained","sample_age_s"};
  for(size_t i=0;i<names.size();++i) {
    sensor_msgs::msg::PointField f;f.name=names[i];f.offset=4*i;
    f.datatype=sensor_msgs::msg::PointField::FLOAT32;f.count=1;out.fields.push_back(f);
  }
  out.point_step=4*names.size();out.data.reserve(rays.size()*out.point_step);
  for(const auto& ray:rays) {
    const bool measured=diagnosticMeasured(ray);
    // Dense missing-depth placeholders would look like a manufactured surface.
    // Only the sparse authoritative stencil displays explicit model proxies.
    if(!measured && (dense || !ray.target_valid)) continue;
    const Eigen::Vector3d p=world_from_cut*(measured?Eigen::Vector3d(ray.origin+ray.measured*ray.direction):ray.target);
    if(!p.allFinite()) continue;
    const uint32_t color=by_bin?kerfBinColor(ray.bin):kerfCategoryColor(ray);
    float rgb;std::memcpy(&rgb,&color,sizeof(rgb));
    const std::array<float,17> row={float(p.x()),float(p.y()),float(p.z()),rgb,
      float(ray.bin),float(ray.s),float(ray.kind),float(ray.reason),float(ray.within),float(measured),
      float(ray.measured),float(ray.entry),float(ray.exit),float(uncertainty),float(!measured),float(ray.retained),
      float((rclcpp::Time(header.stamp).nanoseconds()-ray.stamp_ns)*1e-9)};
    const auto* data=reinterpret_cast<const uint8_t*>(row.data());
    out.data.insert(out.data.end(),data,data+out.point_step);++out.width;
  }
  out.row_step=out.width*out.point_step;
  return out;
}
inline std::string kerfBinTable(const hb_robot::recovery::Evidence& evidence,
    const hb_robot::recovery::Evidence* previous=nullptr) {
  std::ostringstream out;out<<std::setprecision(9);
  if(evidence.use_kerf_support) {
    out<<"SUPPORT_BIN\tfeature\ts0\ts1\tverdict\tP\tG\tS\tP_coverage\tG_coverage\ttrace_located\ttrace_offset_m\treason\n";
    for(const auto& id:evidence.identifications) for(const auto& b:id.bins)
      out<<"SUPPORT_BIN\t"<<id.feature_id<<'\t'<<b.s0<<'\t'<<b.s1<<'\t'
         <<(b.verdict==b.KERF?"KERF":b.verdict==b.NO_SUPPORT?"NO_SUPPORT":"UNKNOWN")<<'\t'
         <<b.process_support<<'\t'<<b.gap_support<<'\t'<<b.combined_support<<'\t'
         <<b.process_coverage<<'\t'<<b.gap_coverage<<'\t'<<b.trace_located<<'\t'
         <<b.trace_offset_m<<'\t'<<b.reason<<'\n';
    return out.str();
  }
  out<<"BIN\tindex\tfeature\ts0\ts1\tclass\tobserved\topen\tresidual\trule_confidence\tthrough_thickness\tupdate\n";
  for(size_t i=0;i<evidence.segments.size();++i) {
    const auto& b=evidence.segments[i];
    const auto kind=b.residual_fraction>0?RayEvidence::MATERIAL:b.open_fraction>0?RayEvidence::OPEN:RayEvidence::UNKNOWN;
    const auto* old=previous && i<previous->segments.size()?&previous->segments[i]:nullptr;
    const char* update=old && old->residual_fraction>0?"retained_material_not_resampled":
      old && old->open_fraction>0 && b.open_fraction>0?"open_persists_or_reconfirmed":
      old && b==*old?"unchanged":"updated";
    out<<"BIN\t"<<i<<'\t'<<b.interval.segment_id<<'\t'<<b.interval.s0<<'\t'<<b.interval.s1
       <<'\t'<<rayEvidenceName(kind)<<'\t'<<b.observed_fraction<<'\t'<<b.open_fraction<<'\t'
       <<b.residual_fraction<<'\t'<<b.confidence<<'\t'<<b.through_thickness_observed<<'\t'<<update<<'\n';
  }
  return out.str();
}
inline std::string kerfRayTable(const std::vector<KerfRayTrace>& rays) {
  std::ostringstream out;out<<std::setprecision(9);
  out<<"RAY\tbin\tfeature\tsample\ts\tu\tv\tclass\treason\trange_m\tentry_m\texit_m"
        "\twithin_slit\tentry_offset_m\tmax_axial_m\ttarget_x\ttarget_y\ttarget_z\n";
  for(const auto& r:rays)
    out<<"RAY\t"<<r.bin<<'\t'<<r.feature<<'\t'<<r.sample<<'\t'<<r.s<<'\t'<<r.u<<'\t'<<r.v
       <<'\t'<<rayEvidenceName(r.kind)<<'\t'<<rayReasonName(r.reason)<<'\t'<<r.measured
       <<'\t'<<r.entry<<'\t'<<r.exit<<'\t'<<r.within<<'\t'<<r.entry_offset<<'\t'<<r.axial_max
       <<'\t'<<r.target.x()<<'\t'<<r.target.y()<<'\t'<<r.target.z()<<'\n';
  return out.str();
}
// Snapshot diagnostics only: no timers, image copies, extra subscriptions,
// registration work, hardware commands, or authority to change an evidence bin.
class KerfDiagnostics {
 public:
  KerfDiagnostics(rclcpp::Node& node,std::string frame,const KerfRayConfig& config)
      :node_(node),frame_(std::move(frame)),config_(config),publish_queue_(node.get_logger()) {
    enabled_=node_.declare_parameter<bool>("kerf_diagnostics",true);
    verbosity_=node_.declare_parameter<int>("kerf_diagnostics_verbosity",1);
    const int cap=node_.declare_parameter<int>("kerf_diagnostics_cloud_points",6000);
    if(verbosity_<0 || verbosity_>3 || cap<100 || cap>50000)
      throw std::invalid_argument("Kerf diagnostics: verbosity must be 0..3, cloud_points 100..50000");
    limit_=cap;
    const char* home=std::getenv("HOME");
    directory_=node_.declare_parameter<std::string>("kerf_diagnostics_directory",
        home?std::string(home)+"/.ros/kerf_diagnostics":"");
    if(!enabled_) return;
    const auto qos=rclcpp::QoS(1).best_effort().transient_local();
    bins_=node_.create_publisher<sensor_msgs::msg::PointCloud2>("~/diagnostics/bin_cloud",qos);
    categories_=node_.create_publisher<sensor_msgs::msg::PointCloud2>("~/diagnostics/class_cloud",qos);
    rays_=node_.create_publisher<sensor_msgs::msg::PointCloud2>("~/diagnostics/ray_cloud",qos);
    const bool operational=node_.has_parameter("kerf_support_policy") && node_.get_parameter("kerf_support_policy").as_bool();
    markers_=node_.create_publisher<visualization_msgs::msg::MarkerArray>(operational?"~/diagnostics/geometric_bins":"~/diagnostics/bins",qos);
    report_=node_.create_publisher<std_msgs::msg::String>("~/diagnostics/report",qos);
    evidence_=node_.create_publisher<hb_robot::recovery::Evidence>("~/diagnostics/evidence",qos);
    pixels_=node_.create_publisher<sensor_msgs::msg::CompressedImage>(operational?"~/diagnostics/geometric_pixel_overlay/compressed":"~/diagnostics/pixel_overlay/compressed",qos);
    rgb_=node_.create_publisher<sensor_msgs::msg::CompressedImage>("~/diagnostics/rgb/compressed",qos);
  }
  bool enabled() const {return enabled_;}
  size_t limit() const {return limit_;}
  void begin(const std::string& cut,const std::string& feature,uint64_t epoch,const std::string& context) noexcept {
    if(!enabled_) return;
    try {
      output_.close();output_.clear();identity_="cut="+cut+" feature="+feature+
          " execution="+std::to_string(epoch)+" context="+context;
      material_rays_.clear();
      if(!directory_.empty()) try {
        std::filesystem::create_directories(directory_);
        std::string name=cut+"_"+feature;for(auto& c:name) if(!std::isalnum(static_cast<unsigned char>(c)) && c!='_') c='_';
        const auto path=std::filesystem::path(directory_)/(name.substr(0,100)+"_"+
            std::to_string(node_.now().nanoseconds())+".tsv");
        output_.open(path);if(!output_) throw std::runtime_error("Cannot open "+path.string());
        RCLCPP_INFO(node_.get_logger(),"[KERF DIAGNOSTICS] %s file=%s",identity_.c_str(),path.c_str());
      } catch(const std::exception& e) {output_.close();warn(e);}
      std_msgs::msg::Header h;h.frame_id=frame_;h.stamp=node_.now();
      auto empty=kerfDiagnosticCloud({},Eigen::Isometry3d::Identity(),h,config_.depth_uncertainty,false,false);
      publish(bins_,empty);publish(categories_,empty);publish(rays_,empty);
      visualization_msgs::msg::MarkerArray clear;clear.markers.emplace_back().action=3;publish(markers_,clear);
      hb_robot::recovery::Evidence blank;blank.header=h;blank.cut_id=cut;blank.execution_version=epoch;
      blank.local_context_id=context;publish(evidence_,blank);
      sensor_msgs::msg::CompressedImage image;image.header=h;image.format="bgr8; jpeg compressed bgr8";
      cv::Mat waiting=cv::Mat::zeros(80,640,CV_8UC3);
      cv::putText(waiting,"Awaiting kerf capture",cv::Point(12,40),cv::FONT_HERSHEY_SIMPLEX,.6,cv::Scalar(180,180,180),1);
      if(cv::imencode(".jpg",waiting,image.data)) {publish(pixels_,image);publish(rgb_,image);}
      write("BEGIN "+identity_+"\n");
    } catch(const std::exception& e) {warn(e);}
  }
  void frame(const hb_perception::ProfileModel& model,const hb_perception::Observation& ob,
      const Eigen::Isometry3d& world_from_cut,const hb_robot::recovery::Evidence& evidence,
      const hb_robot::recovery::Evidence& before,const KerfFrameDiagnostics& data,
      size_t station,size_t sample,bool inference,const KerfProjectionGeometry* projection=nullptr) noexcept {
    if(!enabled_) return;
    try {
      std_msgs::msg::Header h;h.frame_id=frame_;h.stamp=ob.stamp;
      publish(bins_,kerfDiagnosticCloud(data.dense,world_from_cut,h,config_.depth_uncertainty,true,true));
      publish(categories_,kerfDiagnosticCloud(data.dense,world_from_cut,h,config_.depth_uncertainty,false,true));
      auto visible_rays=data.rays;
      for(const auto& r:data.rays) if(r.bin>=0 && static_cast<size_t>(r.bin)<evidence.segments.size() &&
          evidence.segments[r.bin].residual_fraction>0 && before.segments[r.bin].residual_fraction==0)
        material_rays_[r.bin].push_back(r);
      for(const auto& item:material_rays_) if(before.segments[item.first].residual_fraction>0)
        for(auto r:item.second) {r.retained=true;visible_rays.push_back(r);}
      publish(rays_,kerfDiagnosticCloud(visible_rays,world_from_cut,h,config_.depth_uncertainty,false,false));
      visualization_msgs::msg::MarkerArray markers;markers.markers.emplace_back().action=3;
      for(size_t i=0;i<evidence.segments.size();++i) {
        const auto& bin=evidence.segments[i];
        const auto f=std::find_if(model.cut_features.begin(),model.cut_features.end(),
            [&](const auto& x){return x.name==bin.interval.segment_id;});
        if(f==model.cut_features.end()) continue;
        FeatureCoordinates c(*f);
        visualization_msgs::msg::Marker m;m.header=h;m.ns="fused_bins";m.id=i;m.type=m.LINE_STRIP;m.action=m.ADD;
        m.pose.orientation.w=1;m.scale.x=.002;m.color.a=1;
        const auto color=bin.residual_fraction>0?0xef4444u:bin.open_fraction>0?0x22c55eu:0xfacc15u;
        m.color.r=((color>>16)&255)/255.0;m.color.g=((color>>8)&255)/255.0;m.color.b=(color&255)/255.0;
        for(double s:{bin.interval.s0,bin.interval.s1}) {
          const Eigen::Vector3d p=world_from_cut*(c.start+s*(c.end-c.start));
          geometry_msgs::msg::Point point;point.x=p.x();point.y=p.y();point.z=p.z();m.points.push_back(point);
        }
        markers.markers.push_back(m);
        if(i%5==0 || i+1==evidence.segments.size()) {
          m.ns="bin_ids";m.type=m.TEXT_VIEW_FACING;m.scale.x=0;m.scale.z=.004;
          m.pose.position=m.points.front();m.points.clear();m.text=std::to_string(i);markers.markers.push_back(m);
        }
      }
      publish(markers_,markers);publish(evidence_,evidence);
      std::array<size_t,14> reasons{};for(const auto& r:data.rays) ++reasons[static_cast<size_t>(r.reason)];
      std::map<std::pair<int,int>,std::vector<std::pair<int,int>>> pixels;
      for(const auto& r:data.rays) if(r.direction_valid) pixels[{r.u,r.v}].push_back({r.bin,r.sample});
      size_t duplicate_reads=0;std::ostringstream aliases;
      for(const auto& p:pixels) if(p.second.size()>1) {
        duplicate_reads+=p.second.size()-1;
        aliases<<"PIXEL_ALIAS u="<<p.first.first<<" v="<<p.first.second<<" bin:sample=";
        for(const auto& ref:p.second) aliases<<ref.first<<':'<<ref.second<<',';
        aliases<<'\n';
      }
      std::ostringstream meta;meta<<std::setprecision(9)<<"FRAME "<<identity_<<" station="<<station<<" sample="<<sample
        <<" stamp_ns="<<ob.stamp.nanoseconds()<<" profile="<<model.name<<" inference="<<inference
        <<" bin_width_m="<<config_.bin_width<<" uncertainty_m="<<config_.depth_uncertainty
        <<" half_slit_m="<<config_.half_kerf_width<<" sampled_open_enabled="<<config_.allow_sampled_open_verdict
        <<" unique_stencil_pixels="<<pixels.size()<<" duplicate_pixel_reads="<<duplicate_reads
        <<" rays="<<data.rays.size()<<" dense_roi_pixels="<<data.dense_seen<<" displayed_dense="<<data.dense.size()
        <<" observed="<<evidence.observed_fraction<<" open="<<evidence.open_fraction<<" unknown="<<evidence.unknown_fraction
        <<" world_from_cut_xyz="<<world_from_cut.translation().transpose()
        <<" world_from_cut_xyzw="<<Eigen::Quaterniond(world_from_cut.linear()).coeffs().transpose()<<'\n';
      const auto camera=tf2::transformToEigen(ob.camera_pose);
      meta<<"CAMERA parent="<<ob.camera_pose.header.frame_id<<" optical="<<ob.camera_pose.child_frame_id
          <<" xyz="<<camera.translation().transpose()<<" xyzw="<<Eigen::Quaterniond(camera.linear()).coeffs().transpose()
          <<" info_frame="<<ob.rgb_camera_info->header.frame_id<<" depth_encoding="<<ob.depth_to_rgb->encoding
          <<" depth_width="<<ob.depth_to_rgb->width<<" depth_height="<<ob.depth_to_rgb->height
          <<" distortion_model="<<ob.rgb_camera_info->distortion_model<<" K=";
      for(auto x:ob.rgb_camera_info->k) meta<<x<<',';
      meta<<" D=";for(auto x:ob.rgb_camera_info->d) meta<<x<<',';meta<<'\n';
      for(size_t i=0;i<reasons.size();++i) if(reasons[i] || data.dense_reasons[i])
        meta<<"REASON "<<rayReasonName(static_cast<KerfRayReason>(i))<<" stencil="<<reasons[i]
            <<" dense="<<data.dense_reasons[i]<<'\n';
      const auto bins=kerfBinTable(evidence,&before), rays=kerfRayTable(data.rays);
      KerfProjectionGeometry fallback;fallback.nominal=world_from_cut;
      const auto& geometry=projection?*projection:fallback;
      const auto lines=kerfProjectedLines(model,ob,world_from_cut,geometry,config_.half_kerf_width);
      meta<<kerfProjectionTable(lines,geometry);
      write(meta.str()+aliases.str()+bins+rays);
      if(verbosity_>=1) RCLCPP_INFO(node_.get_logger(),"[KERF EVIDENCE FRAME] station=%zu sample=%zu bins=%zu detail=diagnostic_report_and_tsv",station,sample,evidence.segments.size());
      if(verbosity_>=2) RCLCPP_INFO(node_.get_logger(),"[KERF PROJECTION DETAIL] %s",meta.str().c_str());
      if(verbosity_>=2) RCLCPP_INFO(node_.get_logger(),"[KERF BINS] %s station=%zu sample=%zu\n%s",
          identity_.c_str(),station,sample,bins.c_str());
      if(verbosity_>=3) RCLCPP_INFO(node_.get_logger(),"[KERF RAYS] %s station=%zu sample=%zu\n%s",
          identity_.c_str(),station,sample,rays.c_str());
      // Bounded JPEG snapshot, using the exact coordinates read by the evaluator.
      // No new camera subscription and no extra full-resolution image publication.
      const auto rgb=cv_bridge::toCvShare(ob.rgb,"bgr8");
      cv::Mat overlay;const double scale=std::min(1.0,640.0/rgb->image.cols);
      cv::resize(rgb->image,overlay,cv::Size(),scale,scale,cv::INTER_AREA);
      sensor_msgs::msg::CompressedImage clean;clean.header=ob.rgb->header;clean.format="bgr8; jpeg compressed bgr8";
      if(cv::imencode(".jpg",overlay,clean.data,{cv::IMWRITE_JPEG_QUALITY,90})) publish(rgb_,clean);
      drawKerfProjectedLines(overlay,scale,lines,geometry);
      for(const auto& r:data.rays) {
        if(!r.direction_valid) continue;
        const uint32_t c=kerfCategoryColor(r);const cv::Scalar color(c&255,(c>>8)&255,(c>>16)&255);
        const cv::Point pixel(std::lround(r.u*scale),std::lround(r.v*scale));
        cv::circle(overlay,pixel,2,color,1,cv::LINE_AA);
        if(r.sample==1 && r.bin%5==0)
          cv::putText(overlay,std::to_string(r.bin),pixel,cv::FONT_HERSHEY_SIMPLEX,.32,color,1,cv::LINE_AA);
      }
      sensor_msgs::msg::CompressedImage image;image.header=ob.rgb->header;
      image.format="bgr8; jpeg compressed bgr8";
      if(cv::imencode(".jpg",overlay,image.data,{cv::IMWRITE_JPEG_QUALITY,80})) publish(pixels_,image);
    } catch(const std::exception& e) {warn(e);}
  }
  void supportSnapshot(const hb_robot::recovery::Evidence& evidence) noexcept {
    if(!enabled_) return;
    try {publish(evidence_,evidence);} catch(const std::exception& e) {warn(e);}
  }
  void finish(const hb_robot::recovery::Evidence& evidence,const std::string& message) noexcept {
    if(!enabled_) return;
    try {
      publish(evidence_,evidence);
      const auto text="FINAL "+identity_+" registration_valid="+std::to_string(evidence.registration_valid)+
          " message="+message+"\n"+kerfBinTable(evidence);
      write(text);if(verbosity_>=1) RCLCPP_INFO(node_.get_logger(),"[KERF EVIDENCE FINAL] %s registration_valid=%d bins=%zu result=%s",identity_.c_str(),int(evidence.registration_valid),evidence.segments.size(),message.c_str());
      if(verbosity_>=2) RCLCPP_INFO(node_.get_logger(),"[KERF BINS FINAL] %s",text.c_str());
      output_.close();
    } catch(const std::exception& e) {warn(e);}
  }
 private:
  template<class Publisher,class Message>
  void publish(const Publisher& pub,const Message& message) {
    auto copy=std::make_shared<Message>(message);
    publish_queue_.post(pub->get_topic_name(),[pub,copy]{pub->publish(*copy);});
  }
  void write(const std::string& text) {
    std_msgs::msg::String m;m.data=text;publish(report_,m);
    if(output_.is_open()) {output_<<text;output_.flush();if(!output_) throw std::runtime_error("Diagnostic file write failed");}
  }
  void warn(const std::exception& e) {RCLCPP_WARN(node_.get_logger(),"[KERF DIAGNOSTICS ERROR] %s",e.what());}
  rclcpp::Node& node_;std::string frame_,identity_,directory_;KerfRayConfig config_;
  bool enabled_=true;int verbosity_=1;size_t limit_=6000;std::ofstream output_;
  std::map<int,std::vector<KerfRayTrace>> material_rays_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr bins_,categories_,rays_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr report_;
  rclcpp::Publisher<hb_robot::recovery::Evidence>::SharedPtr evidence_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pixels_,rgb_;
  InspectionOutputQueue publish_queue_;
};
} // namespace hb_robot_skills
