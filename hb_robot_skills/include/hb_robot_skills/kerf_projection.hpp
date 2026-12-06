#pragma once
#include "hb_robot_skills/kerf_depth_profile.hpp"
#include "hb_robot_skills/motion/torch_axis_geometry.hpp"
#include <hb_robot_interfaces/msg/cut_local_context.hpp>
#include <opencv2/imgproc.hpp>
#include <iomanip>
#include <sstream>

namespace hb_robot_skills {
struct KerfAxisPath {
  std::string plan,feature;
  std::vector<Eigen::Isometry3d> tcp_poses;
};
struct KerfProjectionGeometry {
  Eigen::Isometry3d nominal=Eigen::Isometry3d::Identity();
  bool relocalized=false;
  std::string plan;
  uint64_t motion_epoch=0;
  std::vector<hb_robot::recovery::Interval> attempted;
  std::vector<KerfAxisPath> axis_paths;
};
inline KerfProjectionGeometry kerfProjectionGeometry(const Eigen::Isometry3d& corrected,
    const hb_robot_interfaces::msg::CutLocalContext& context,const std::string& plan,
    uint64_t epoch,const std::vector<hb_robot::recovery::Interval>& attempted) {
  KerfProjectionGeometry out;out.nominal=corrected;out.plan=plan;out.motion_epoch=epoch;out.attempted=attempted;
  out.relocalized=!context.context_id.empty();
  // Correction is a world-frame LEFT transform: corrected = correction * nominal.
  if(out.relocalized) out.nominal=tf2::transformToEigen(context.correction).inverse()*corrected;
  for(const auto& i:attempted) if(!hb_robot::recovery::validInterval(i))
    throw std::invalid_argument("Invalid attempted inspection interval");
  return out;
}
struct KerfProjectedLine {
  std::string kind,feature;
  double s0=0,s1=1;
  Eigen::Vector3d world0,world1;
  Eigen::Vector2d pixel0,pixel1;
  bool visible=false;
  double clearance0=0,clearance1=0;
};
// Same camera model and profile coordinate convention as the evaluator. Surface
// lines exclude arm standoff and live height motion; they are NOT measured kerfs.
inline std::vector<KerfProjectedLine> kerfProjectedLines(const hb_perception::ProfileModel& model,
    const hb_perception::Observation& ob,const Eigen::Isometry3d& corrected,
    const KerfProjectionGeometry& geometry,double half_slit) {
  std::vector<KerfProjectedLine> lines;
  const Eigen::Isometry3d camera_from_world=tf2::transformToEigen(ob.camera_pose).inverse();
  const hb_perception::RawCameraProjection projection(*ob.rgb_camera_info);
  const auto add=[&](const auto& feature,const FeatureCoordinates& c,const std::string& kind,
      const Eigen::Isometry3d& transform,double s0,double s1,double axial) {
    KerfProjectedLine l;l.kind=kind;l.feature=feature.name;l.s0=s0;l.s1=s1;
    l.world0=transform*(c.start+s0*(c.end-c.start)+axial*Eigen::Vector3d::UnitZ());
    l.world1=transform*(c.start+s1*(c.end-c.start)+axial*Eigen::Vector3d::UnitZ());
    const Eigen::Vector3d a=camera_from_world*l.world0,b=camera_from_world*l.world1;
    l.visible=a.allFinite() && b.allFinite() && a.z()>1e-6 && b.z()>1e-6;
    if(l.visible) {
      l.pixel0=projection.project(a);
      l.pixel1=projection.project(b);
      l.visible=l.pixel0.allFinite() && l.pixel1.allFinite();
    }
    lines.push_back(l);
  };
  for(const auto& f:model.cut_features) {
    FeatureCoordinates c(f); // Apply web end clearance ONCE, before interval slicing.
    add(f,c,"nominal",geometry.nominal,0,1,0);
    add(f,c,"corrected",corrected,0,1,0);
    add(f,c,"slit_minus",corrected,0,1,-half_slit);
    add(f,c,"slit_plus",corrected,0,1,half_slit);
    for(const auto& i:geometry.attempted) if(i.segment_id==f.name)
      add(f,c,"attempt",corrected,i.s0,i.s1,0);
    for(const auto& path:geometry.axis_paths) {
      if(path.plan!=geometry.plan || path.feature!=f.name) continue;
      const Eigen::Vector3d surface=corrected*c.start,normal=corrected.linear()*(-c.inward);
      const auto emit=[&](const std::string& kind,const Eigen::Vector3d& a,const Eigen::Vector3d& b,
          double s0,double s1,double d0,double d1) {
        KerfProjectedLine l;l.kind=kind;l.feature=f.name;l.world0=a;l.world1=b;
        l.s0=s0;l.s1=s1;l.clearance0=d0;l.clearance1=d1;
        const Eigen::Vector3d ca=camera_from_world*a,cb=camera_from_world*b;
        if(ca.allFinite() && cb.allFinite() && ca.z()>1e-6 && cb.z()>1e-6) {
          l.pixel0=projection.project(ca);l.pixel1=projection.project(cb);
          l.visible=l.pixel0.allFinite() && l.pixel1.allFinite();
        }
        lines.push_back(l);
      };
      for(size_t j=1;j<path.tcp_poses.size();++j) {
        const auto& a=path.tcp_poses[j-1];const auto& b=path.tcp_poses[j];
        const auto h0=motion::torchSurfaceIntersection(a,surface,normal),h1=motion::torchSurfaceIntersection(b,surface,normal);
        if(!h0 || !h1) continue;
        const double s0=c.s(corrected.inverse()*h0->point),s1=c.s(corrected.inverse()*h1->point);
        emit("axis_hit",h0->point,h1->point,s0,s1,h0->normal_clearance,h1->normal_clearance);
        emit("planned_tcp",a.translation(),b.translation(),s0,s1,h0->normal_clearance,h1->normal_clearance);
        if(j==1) emit("axis_ray",a.translation(),h0->point,s0,s0,h0->normal_clearance,0);
        if(j+1==path.tcp_poses.size()) emit("axis_ray",b.translation(),h1->point,s1,s1,h1->normal_clearance,0);
      }
    }
  }
  return lines;
}
inline std::string kerfProjectionTable(const std::vector<KerfProjectedLine>& lines,
    const KerfProjectionGeometry& geometry) {
  std::ostringstream out;out<<std::setprecision(12);
  out<<"PROJECTION source_plan="<<(geometry.plan.empty()?"unknown":geometry.plan)
     <<" motion_execution="<<geometry.motion_epoch<<" relocalized="<<geometry.relocalized
     <<" evidence_scope=full_feature attempted_scope=last_started_arm_cut"
     <<" path_semantics=predicted_surface_not_measured_tcp distortion_applied=1"
     <<" axis_paths="<<geometry.axis_paths.size()<<" axis_source=executable_planned_fk axis_direction=minus_tool_z\n";
  for(const auto& l:lines) {
    out<<"EDGE kind="<<l.kind<<" feature="<<l.feature<<" s0="<<l.s0<<" s1="<<l.s1
       <<" world0="<<l.world0.transpose()<<" world1="<<l.world1.transpose()<<" in_front="<<l.visible
       <<" normal_clearance0_m="<<l.clearance0<<" normal_clearance1_m="<<l.clearance1;
    if(l.visible) out<<" pixel0="<<l.pixel0.transpose()<<" pixel1="<<l.pixel1.transpose();
    out<<'\n';
  }
  return out.str();
}
inline void drawKerfProjectedLines(cv::Mat& image,double scale,
    const std::vector<KerfProjectedLine>& lines,const KerfProjectionGeometry& geometry) {
  for(const auto& l:lines) {
    if(!l.visible) continue;
    // Clip in double precision before conversion: targets near/behind the camera
    // must never overflow an integer or draw an unbounded diagnostic line.
    Eigen::Vector2d a=scale*l.pixel0,b=scale*l.pixel1,d=b-a;
    double lo=0,hi=1;
    const auto clip=[&](double p,double q) {
      if(std::abs(p)<1e-12) return q>=0;
      const double t=q/p;if(p<0) lo=std::max(lo,t);else hi=std::min(hi,t);return lo<=hi;
    };
    if(!clip(-d.x(),a.x()) || !clip(d.x(),image.cols-1-a.x()) ||
       !clip(-d.y(),a.y()) || !clip(d.y(),image.rows-1-a.y())) continue;
    const Eigen::Vector2d start=a+lo*d,end=a+hi*d;
    const auto point=[](const Eigen::Vector2d& p){return cv::Point(std::lround(p.x()),std::lround(p.y()));};
    const bool nominal=l.kind=="nominal",attempt=l.kind=="attempt",slit=l.kind.find("slit_")==0;
    const bool hit=l.kind=="axis_hit",tcp=l.kind=="planned_tcp",axis_ray=l.kind=="axis_ray";
    const cv::Scalar color=hit?cv::Scalar(0,255,80):(tcp || axis_ray)?cv::Scalar(160,160,160):nominal?cv::Scalar(32,176,255):attempt?cv::Scalar(255,255,255):cv::Scalar(255,255,0);
    if(nominal || attempt) {
      const double length=(end-start).norm();const double step=nominal?10:7;
      for(double s=0;s<length;s+=step) {
        const auto p=start+(s/std::max(1.0,length))*(end-start);
        const auto q=start+(std::min(s+(nominal?5:2),length)/std::max(1.0,length))*(end-start);
        cv::line(image,point(p),point(q),color,1,cv::LINE_AA);
      }
    } else cv::line(image,point(start),point(end),color,slit?1:2,cv::LINE_AA);
    if(slit || hit || tcp || axis_ray) continue;
    for(int endpoint=0;endpoint<2;++endpoint) {
      const auto p=endpoint?b:a;
      if(p.x()<0 || p.y()<0 || p.x()>=image.cols || p.y()>=image.rows) continue;
      cv::circle(image,point(p),attempt?4:2,color,1,cv::LINE_AA);
      std::ostringstream label;label<<(attempt?"a":nominal?"n":"c")<<'='<<std::fixed<<std::setprecision(2)
          <<(endpoint?l.s1:l.s0);
      cv::putText(image,label.str(),point(p)+cv::Point(4,attempt?13:nominal?-12:-2),
          cv::FONT_HERSHEY_SIMPLEX,.30,color,1,cv::LINE_AA);
    }
  }
  cv::rectangle(image,cv::Rect(0,0,std::min(image.cols,640),std::min(image.rows,56)),cv::Scalar(20,20,20),cv::FILLED);
  cv::putText(image,"Nominal: amber dashed | Corrected surface/slit: cyan",{5,13},cv::FONT_HERSHEY_SIMPLEX,.34,{255,255,255},1);
  cv::putText(image,geometry.attempted.empty()?"Attempt interval: unavailable | Dots: full-feature evidence":
      "Last arm-cut attempt: white a= endpoints | Dots: full-feature evidence",{5,28},cv::FONT_HERSHEY_SIMPLEX,.31,{255,255,255},1);
  cv::putText(image,geometry.axis_paths.empty()?"Axis intersection: unavailable (no matching executable path)":"Axis / surface: green | Planned TCP + endpoint axes: grey",{5,40},cv::FONT_HERSHEY_SIMPLEX,.30,{80,255,80},1);
  cv::putText(image,"Predicted geometry; does not establish arc transfer or separation",{5,53},cv::FONT_HERSHEY_SIMPLEX,.28,{200,200,200},1);
}
} // namespace hb_robot_skills
