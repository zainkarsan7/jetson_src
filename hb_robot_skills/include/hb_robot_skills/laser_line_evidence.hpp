#pragma once
#include "hb_robot_skills/kerf_depth_profile.hpp"
#include <hb_robot_baumer/msg/baumer_measurement.hpp>
#include <hb_robot_interfaces/msg/kerf_laser_profile.hpp>
#include <hb_robot_interfaces/msg/kerf_laser_sample.hpp>
#include <numeric>

namespace hb_robot_skills {
struct LaserLineConfig {
  std::string topic="/baumer/measurement", sensor_frame="baumer_link";
  double standoff=.22, speed=.005, step=.002, joint_step=.15, station_delta=1.;
  double transit_velocity=.05, transit_acceleration=.01;
  double in_plane_offset=.01, ik_timeout=.03;
  double standoff_search_radius=0.; // Opt in; preserve nominal clearance by default.
  double cross_track=.005, standoff_tolerance=.005, axis_angle=.08726646259971647;
  double latency=.05, uncertainty=.001, max_duration=60.;
  size_t cells=3, min_readings=1;
  void validate() const {
    const auto within=[](double x,double lo,double hi){return std::isfinite(x)&&x>=lo&&x<=hi;};
    if(topic.empty()||sensor_frame.empty()||!within(standoff,.15,.25)||
       !within(speed,.0001,.02)||!within(step,.0005,.005)||!within(joint_step,.001,.35)||
       !within(transit_velocity,.0001,1.)||!within(transit_acceleration,.0001,1.)||
       !within(station_delta,.01,2.0)||!within(in_plane_offset,0.,.02)||!within(ik_timeout,.005,.1)||
       !within(standoff_search_radius,0.,.025)||!within(cross_track,.0001,.02)||
       !within(standoff_tolerance,.0001,.02)||!within(axis_angle,.001,.2618)||
       !within(latency,0.,.5)||!within(uncertainty,.00001,.01)||!within(max_duration,1.,60.)||
       cells<1||cells>32||min_readings<1||min_readings>100)
      throw std::invalid_argument("Invalid laser_line configuration");
  }
};

// CAD sensor frame: +X points toward the surface; +Z follows the laser line.
// The feature coordinates remain shared with RGB-D and the cut planner.
struct LaserLineGeometry {
  Eigen::Vector3d start,end,outward,tangent,line_axis;
  double length;
  template<class Feature> LaserLineGeometry(const Feature& feature,const Eigen::Isometry3d& world_from_cut) {
    FeatureCoordinates c(feature);
    start=world_from_cut*c.start; end=world_from_cut*c.end;
    length=(end-start).norm(); tangent=(end-start).normalized();
    outward=-(world_from_cut.linear()*c.inward).normalized();
    line_axis=tangent.cross(-outward).normalized();
    if(!start.allFinite()||!end.allFinite()||!line_axis.allFinite()||length<1e-5||
       std::abs(tangent.dot(outward))>1e-4)
      throw std::invalid_argument("Invalid laser feature geometry");
  }
  Eigen::Isometry3d pose(double s,double standoff,bool flip=false,double cross_track_offset=0.,double incidence_tilt=0.) const {
    Eigen::Isometry3d out=Eigen::Isometry3d::Identity();
    out.translation()=start+s*(end-start)+standoff*outward+cross_track_offset*line_axis;
    // Fix roll about +X throughout each sweep. The only alternative reverses
    // the undirected laser line by 180 degrees; no free-roll sampling.
    out.linear().col(0)=-outward;
    out.linear().col(2)=(flip?-1.:1.)*line_axis;
    out.linear().col(1)=out.linear().col(2).cross(out.linear().col(0));
    // Tilt only about the laser line: +Z stays exactly across the kerf. Move
    // the measuring origin so +X still intersects the same feature coordinate.
    // standoff remains the perpendicular surface distance, as in evidence.
    out.linear()=out.linear()*Eigen::AngleAxisd(incidence_tilt,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d hit=start+s*(end-start)+cross_track_offset*line_axis;
    out.translation()=hit-out.linear().col(0)*(standoff/(-out.linear().col(0).dot(outward)));
    return out;
  }
};

inline double laserMedian(std::vector<double> values) {
  if(values.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::sort(values.begin(),values.end());const size_t n=values.size();
  return n%2?values[n/2]:(values[n/2-1]+values[n/2])*.5;
}

// The intersection is with the predicted feature surface. The scalar instrument
// has no gap-centre output in width mode, so it cannot locate a different gap in
// its line/FOV. Specimen isolation/FOV restriction remains an experimental input.
inline hb_robot_interfaces::msg::KerfLaserSample locateLaserReading(
    const hb_robot_baumer::msg::BaumerMeasurement& raw,const LaserLineGeometry& geometry,
    const Eigen::Isometry3d& sensor,const LaserLineConfig& config,
    const std::vector<hb_robot_interfaces::msg::KerfSegmentEvidence>& bins,
    const std::string& feature,double position_uncertainty,double planned_cross_track=0.) {
  hb_robot_interfaces::msg::KerfLaserSample out;
  out.bin_index=out.sample_index=-1;
  out.s=out.cross_track_m=out.standoff_m=std::numeric_limits<double>::quiet_NaN();
  out.width_m=std::numeric_limits<double>::quiet_NaN();
  out.sequence=raw.sequence;out.request_stamp=raw.request_stamp;out.reply_stamp=raw.header.stamp;
  out.raw_width_mm=raw.raw_value_mm;out.sensor_quality=raw.quality;
  out.position_uncertainty_m=position_uncertainty;
  const auto reject=[&](const char* why){out.reason=why;return out;};
  if(!std::isfinite(planned_cross_track)||std::abs(planned_cross_track)>config.in_plane_offset+1e-9)
    return reject("invalid_planned_cross_track");
  if(!sensor.matrix().allFinite()) return reject("invalid_sensor_pose");
  out.sensor_pose=tf2::toMsg(sensor);
  const Eigen::Vector3d ray=sensor.linear().col(0); // CAD +X, same as planned forward axis
  const double incidence=-ray.dot(geometry.outward);
  out.standoff_m=(sensor.translation()-geometry.start).dot(geometry.outward);
  if(incidence<std::cos(config.axis_angle)) return reject("sensor_not_front_facing");
  if(std::abs(sensor.linear().col(2).dot(geometry.line_axis))<std::cos(config.axis_angle))
    return reject("laser_line_not_across_kerf");
  const Eigen::Vector3d hit=sensor.translation()+ray*(out.standoff_m/incidence);
  out.surface_point.x=hit.x();out.surface_point.y=hit.y();out.surface_point.z=hit.z();
  out.s=(hit-geometry.start).dot(geometry.tangent)/geometry.length;
  out.cross_track_m=(hit-geometry.start).dot(geometry.line_axis);
  if(out.s<0.||out.s>1.) return reject("outside_feature");
  int index=0;
  for(const auto& bin:bins) {
    if(bin.interval.segment_id!=feature) {++index;continue;}
    if(out.s>=bin.interval.s0&&(out.s<bin.interval.s1||(out.s==1.&&bin.interval.s1==1.))) {
      out.bin_index=index;
      out.sample_index=std::min<int>(config.cells-1,static_cast<int>(config.cells*
          (out.s-bin.interval.s0)/(bin.interval.s1-bin.interval.s0)));
      break;
    }
    ++index;
  }
  if(out.bin_index<0) return reject("outside_bins");
  // Retain the actual ray's offset in the message. A parallel displacement along
  // the laser line does not change s; the scalar sensor still cannot locate the
  // gap within its line. Check tracking error about the approved offset path.
  if(std::abs(out.cross_track_m-planned_cross_track)>config.cross_track) return reject("cross_track");
  if(std::abs(out.standoff_m-config.standoff)>config.standoff_tolerance) return reject("standoff");
  if(!std::isfinite(position_uncertainty)||position_uncertainty>config.uncertainty)
    return reject("timestamp_position_uncertainty");
  if(raw.header.frame_id!=config.sensor_frame) return reject("sensor_frame_mismatch");
  if(raw.measurement_type!=6||raw.measurement_name!="gap_width") return reject("not_gap_width_mode");
  if(raw.quality==hb_robot_baumer::msg::BaumerMeasurement::NO_EDGE && raw.sensor_error_code==0) {
    out.no_edge=true;return reject("no_detectable_gap");
  }
  if(!raw.valid||raw.quality!=0||raw.sensor_error_code!=0) return reject("sensor_invalid");
  if(!std::isfinite(raw.value_m)||raw.value_m<=0||!std::isfinite(raw.raw_value_mm)||
      std::abs(raw.value_m-.001*raw.raw_value_mm)>1e-7) return reject("invalid_width");
  out.width_m=raw.value_m;out.accepted=true;out.reason="gap_edges_detected";return out;
}

class LaserLineBins {
public:
  LaserLineBins(const std::vector<hb_robot_interfaces::msg::KerfSegmentEvidence>& evidence,
      const std::string& feature,const LaserLineConfig& config):config_(config) {
    for(size_t i=0;i<evidence.size();++i) if(evidence[i].interval.segment_id==feature) {
      ids_.push_back(i);hb_robot_interfaces::msg::KerfLaserBin b;b.interval=evidence[i].interval;
      b.sample_cells=config.cells;b.cell_no_edge_readings.resize(config.cells,0);bins_.push_back(b);
      values_.push_back(std::vector<std::vector<double>>(config.cells));
    }
    if(bins_.empty()) throw std::invalid_argument("No laser feature bins");
  }
  void add(const hb_robot_interfaces::msg::KerfLaserSample& sample) {
    const auto it=std::find(ids_.begin(),ids_.end(),sample.bin_index);
    if(it==ids_.end()) return;
    const auto i=static_cast<size_t>(it-ids_.begin());auto& bin=bins_[i];
    if(sample.no_edge && sample.sample_index>=0 && size_t(sample.sample_index)<config_.cells)
      ++bin.cell_no_edge_readings[sample.sample_index];
    if(!sample.accepted||sample.sample_index<0||size_t(sample.sample_index)>=config_.cells) {
      ++bin.rejected_readings;return;
    }
    values_[i][sample.sample_index].push_back(sample.width_m);++bin.accepted_readings;
  }
  std::vector<hb_robot_interfaces::msg::KerfLaserBin> finish() const {
    auto out=bins_;
    for(size_t i=0;i<out.size();++i) {
      auto& b=out[i];std::vector<double> all;
      for(size_t cell=0;cell<config_.cells;++cell) {
        const auto& values=values_[i][cell];const bool covered=values.size()>=config_.min_readings;
        b.covered_cells+=covered;
        b.assessed_cells+=covered||b.cell_no_edge_readings[cell]>=config_.min_readings;
        if(b.cell_no_edge_readings[cell]<config_.min_readings) b.cell_no_edge_readings[cell]=0;
        b.cell_s.push_back(b.interval.s0+(cell+.5)/config_.cells*(b.interval.s1-b.interval.s0));
        b.cell_valid_readings.push_back(values.size());
        b.cell_median_width_m.push_back(covered?laserMedian(values):std::numeric_limits<double>::quiet_NaN());
        all.insert(all.end(),values.begin(),values.end());
      }
      b.observed_fraction=double(b.covered_cells)/config_.cells;
      b.median_width_m=laserMedian(all);
      b.min_width_m=all.empty()?std::numeric_limits<double>::quiet_NaN():*std::min_element(all.begin(),all.end());
      b.max_width_m=all.empty()?std::numeric_limits<double>::quiet_NaN():*std::max_element(all.begin(),all.end());
      b.through_thickness_observed=false;
    }
    return out;
  }
private:
  LaserLineConfig config_;
  std::vector<int> ids_;
  std::vector<hb_robot_interfaces::msg::KerfLaserBin> bins_;
  std::vector<std::vector<std::vector<double>>> values_;
};
} // namespace hb_robot_skills
