#pragma once
#include <string>

namespace hb_robot_skills::motion {
// Residual requests may name an earlier geometry parent. Remember that the
// canned entry retry was consumed by a descendant of this cut/feature too.
template<class Plans,class Stored>
bool flangeRetrySpent(const Plans& plans,const Stored& parent,const std::string& feature) {
  if(feature!="top_flange" && feature!="bottom_flange") return false;
  for(const auto& item:plans) {
    const auto& p=item.second;const auto& a=p.versions;const auto& b=parent.versions;
    if(p.cut_id!=parent.cut_id || a.geometry_version!=b.geometry_version ||
       a.pose_version!=b.pose_version || a.scene_version!=b.scene_version ||
       a.scene_id!=b.scene_id || a.cut_environment_id!=b.cut_environment_id || !p.consumed) continue;
    for(const auto& c:p.executable.cuts)
      if(c.name==feature && c.flange_retry_used) return true;
  }
  return false;
}
} // namespace hb_robot_skills::motion
