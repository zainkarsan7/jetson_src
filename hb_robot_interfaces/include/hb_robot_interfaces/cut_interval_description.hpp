#pragma once
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

namespace hb_robot::recovery {
// Describe the final execution interval, not the unmerged diagnostic bins.
// Sources are optional: only the BT owns the original consolidation inputs.
template<class Range>
std::string describeCutIntervals(const Range& intervals, const Range* sources=nullptr,
                                double feature_length_m=0.) {
  std::ostringstream out;
  for (const auto& interval : intervals) {
    if (out.tellp() > 0) out << "; ";
    out << interval.segment_id << " s=[" << std::fixed << std::setprecision(6)
        << interval.s0 << ", " << interval.s1 << "] ("
        << std::setprecision(1) << interval.s0*100. << "%-" << interval.s1*100. << "%";
    if (std::isfinite(feature_length_m) && feature_length_m>0.)
      out << ", " << (interval.s1-interval.s0)*feature_length_m*1000. << " mm";
    if (sources) {
      const auto count=std::count_if(sources->begin(),sources->end(),[&](const auto& source) {
        return source.segment_id==interval.segment_id &&
            source.s0<interval.s1 && interval.s0<source.s1;
      });
      if (count>1) out << ", merged from " << count << " residuals";
      else if (count==1) out << ", single residual";
    }
    out << ')';
  }
  return intervals.empty()?"none":out.str();
}
} // namespace hb_robot::recovery
