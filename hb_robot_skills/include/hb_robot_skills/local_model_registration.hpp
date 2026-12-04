#pragma once
#include "hb_robot_skills/local_cut_registration.hpp"
#include <functional>
#include <limits>
#include <set>
#include <string>

namespace hb_robot_skills::local_registration {
enum class RegistrationStrategy { ReferenceProjected, ModelSurfaces };
inline RegistrationStrategy registrationStrategy(const std::string& value) {
  if(value=="reference_projected") return RegistrationStrategy::ReferenceProjected;
  if(value=="model_surfaces") return RegistrationStrategy::ModelSurfaces;
  throw std::invalid_argument("registration_strategy must be reference_projected or model_surfaces");
}
struct ModelLine { Eigen::Vector2d a, b; };
struct ModelFace { Eigen::Vector3d normal; bool selected=false; };
struct ModelSample { Eigen::Vector3d point; size_t face=0; };
struct ModelPatch { std::vector<ModelFace> faces; std::vector<ModelSample> samples; };
// An observation ROI must permit the requested physical correction; the old
// fixed +/-15% feature-coordinate crop could remove a laterally shifted edge.
inline bool modelObservationRegion(const Eigen::Vector3d& p,const Eigen::Vector2d& a,
    const Eigen::Vector2d& b,double half_band,double margin) {
  if(!p.allFinite()) return false;
  const Eigen::Vector2d delta=b-a;
  const double t=std::clamp((p.head<2>()-a).dot(delta)/delta.squaredNorm(),0.0,1.0);
  return std::abs(p.z())<half_band+margin && (p.head<2>()-(a+t*delta)).norm()<margin;
}
inline double translationDirectionSupport(const Matrix6& h,const Eigen::Vector3d& direction) {
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(h.topLeftCorner<3,3>());
  if(eig.info()!=Eigen::Success || direction.norm()<1e-9) return 0;
  const double maximum=eig.eigenvalues().maxCoeff();if(maximum<=1e-12) return 0;
  double support=0;
  for(int i=0;i<3;++i) if(eig.eigenvalues()[i]>maximum*1e-3)
    support+=std::pow(direction.normalized().dot(eig.eigenvectors().col(i)),2);
  return std::clamp(support,0.0,1.0);
}
inline double cross2(const Eigen::Vector2d& a,const Eigen::Vector2d& b) {
  return a.x()*b.y()-a.y()*b.x();
}
inline bool modelVisible(const std::vector<ModelLine>& boundary,size_t face,
    const Eigen::Vector2d& p,const Eigen::Vector2d& camera,const Eigen::Vector2d& normal) {
  const Eigen::Vector2d ray=p-camera;
  if(ray.norm()<1e-9 || normal.dot(-ray)<=.02*ray.norm()) return false;
  for(size_t i=0;i<boundary.size();++i) {
    if(i==face) continue;
    const auto& line=boundary[i];const Eigen::Vector2d edge=line.b-line.a,offset=line.a-camera;
    const double det=cross2(ray,edge);
    if(std::abs(det)<1e-12) continue;
    const double t=cross2(offset,edge)/det,u=cross2(offset,ray)/det;
    if(t>1e-6 && t<1-1e-6 && u>=-1e-6 && u<=1+1e-6) return false;
  }
  return true;
}
// Only physical profile faces are generated. The axial crop has no end caps
// and therefore cannot invent an edge/translation along the extrusion axis.
inline ModelPatch sampleModelPatch(const std::vector<ModelLine>& boundary,
    const Eigen::Vector2d& start,const Eigen::Vector2d& end,
    const Eigen::Vector3d& camera,double half_band,double spacing,double adjoining_extent) {
  if(boundary.empty() || !camera.allFinite() || !start.allFinite() || !end.allFinite() ||
      (end-start).norm()<1e-6 || !std::isfinite(half_band) || !std::isfinite(spacing) ||
      !std::isfinite(adjoining_extent) || half_band<=0 || spacing<.001 || adjoining_extent<=0)
    throw std::invalid_argument("Invalid model sampling geometry");
  double area=0;
  for(const auto& line:boundary) {
    if(!line.a.allFinite() || !line.b.allFinite()) throw std::invalid_argument("Nonfinite profile boundary");
    area+=cross2(line.a,line.b);
  }
  if(std::abs(area)<1e-10) throw std::invalid_argument("Model boundary has no enclosed area");
  ModelPatch patch;bool found=false;
  for(size_t i=0;i<boundary.size();++i) {
    const auto& line=boundary[i];const Eigen::Vector2d delta=line.b-line.a;
    const double length=delta.norm();if(length<1e-8) continue;
    const bool selected=((line.a-start).norm()<1e-5 && (line.b-end).norm()<1e-5) ||
        ((line.b-start).norm()<1e-5 && (line.a-end).norm()<1e-5);
    const bool at_a=(line.a-start).norm()<1e-5 || (line.a-end).norm()<1e-5;
    const bool at_b=(line.b-start).norm()<1e-5 || (line.b-end).norm()<1e-5;
    if(!selected && !at_a && !at_b) continue;
    found|=selected;
    const Eigen::Vector2d n=(area<0?1.0:-1.0)*Eigen::Vector2d(-delta.y(),delta.x())/length;
    const double lo=selected || at_a?0:std::max(0.0,length-adjoining_extent);
    const double hi=selected || at_b?length:std::min(length,adjoining_extent);
    const size_t face=patch.faces.size();patch.faces.push_back({{n.x(),n.y(),0},selected});
    const int along=std::max(1,int(std::ceil((hi-lo)/spacing)));
    const int axial=std::max(1,int(std::ceil(2*half_band/spacing)));
    if(size_t(along)*axial+patch.samples.size()>50000) throw std::invalid_argument("Model sample limit exceeded");
    for(int j=0;j<along;++j) {
      const Eigen::Vector2d p=line.a+((lo+(j+.5)*(hi-lo)/along)/length)*delta;
      if(!modelVisible(boundary,i,p,camera.head<2>(),n)) continue;
      for(int z=0;z<axial;++z)
        patch.samples.push_back({{p.x(),p.y(),-half_band+(z+.5)*2*half_band/axial},face});
    }
  }
  if(!found) throw std::invalid_argument("Selected cut is not a physical model boundary");
  return patch;
}
struct ModelMatch { Eigen::Vector3d source, observed, normal; size_t face=0, observed_index=0; };
struct ModelFaceFit { size_t samples=0,matches=0,unique=0; double rms=0; bool active=false; };
struct ModelEquations {
  Matrix6 h=Matrix6::Zero();Vector6 gradient=Vector6::Zero();
  std::vector<ModelFaceFit> faces;
  size_t selected_matches=0,selected_samples=0,side_faces=0,side_matches=0;
  double selected_rms=0,side_rms=0;
};
// Equal weight per supported physical face, not per point. Broad flange pixels
// must not drown the narrow side-face evidence that locates its real edge.
inline ModelEquations modelEquations(const ModelPatch& patch,const std::vector<ModelMatch>& matches,
    const Eigen::Vector3d& center,size_t minimum_unique=12) {
  ModelEquations out;out.faces.resize(patch.faces.size());
  std::vector<std::set<size_t>> unique(out.faces.size());
  for(const auto& s:patch.samples) ++out.faces.at(s.face).samples;
  for(const auto& m:matches) {
    auto& f=out.faces.at(m.face);++f.matches;unique.at(m.face).insert(m.observed_index);
    const double r=m.normal.dot(m.source-m.observed);f.rms+=r*r;
  }
  double surface_sum=0,side_sum=0;
  for(size_t i=0;i<out.faces.size();++i) {
    auto& f=out.faces[i];f.unique=unique[i].size();
    f.active=f.unique>=minimum_unique && f.matches>=.15*f.samples;
    if(patch.faces[i].selected) {
      out.selected_samples+=f.samples;
      if(f.active) {out.selected_matches+=f.matches;surface_sum+=f.rms;}
    } else if(f.active) {++out.side_faces;out.side_matches+=f.matches;side_sum+=f.rms;}
    f.rms=f.matches?std::sqrt(f.rms/f.matches):0;
  }
  out.selected_rms=out.selected_matches?std::sqrt(surface_sum/out.selected_matches):std::numeric_limits<double>::infinity();
  out.side_rms=out.side_matches?std::sqrt(side_sum/out.side_matches):0;
  for(const auto& m:matches) {
    const auto& f=out.faces[m.face];if(!f.active) continue;
    const double r=m.normal.dot(m.source-m.observed);
    const double w=std::min(1.0,.003/std::max(1e-9,std::abs(r)))/f.matches;
    Vector6 j;j.head<3>()=m.normal;
    // Normal belongs to the moving MODEL plane, so use the observed lever arm.
    j.tail<3>()=(m.observed-center).cross(m.normal)/.1;
    out.h.noalias()+=w*j*j.transpose();out.gradient.noalias()+=w*j*r;
  }
  return out;
}
} // namespace hb_robot_skills::local_registration
