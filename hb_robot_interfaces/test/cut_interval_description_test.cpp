#include <hb_robot_interfaces/cut_interval_description.hpp>
#include <iostream>
#include <vector>
struct Interval { std::string segment_id; double s0, s1; };
int main() {
  const std::vector<Interval> planned{{"top_flange", .333333, .535088}};
  const std::vector<Interval> raw{{"top_flange", .333333, .473684},
      {"top_flange", .5, .508772}, {"top_flange", .526316, .535088},
      {"web", .3, .6}, {"top_flange", .535088, .6}};
  const auto text=hb_robot::recovery::describeCutIntervals(planned,&raw,.074);
  if(text!="top_flange s=[0.333333, 0.535088] (33.3%-53.5%, 14.9 mm, merged from 3 residuals)") {
    std::cerr<<text<<'\n';return 1;
  }
  const auto single=hb_robot::recovery::describeCutIntervals(planned,&planned);
  if(single.find("single residual")==std::string::npos) return 2;
  const auto stored=hb_robot::recovery::describeCutIntervals(planned);
  if(stored.find("merged")!=std::string::npos || stored.find("0.535088")==std::string::npos) return 3;
  if(hb_robot::recovery::describeCutIntervals(std::vector<Interval>{})!="none") return 4;
  std::cout<<text<<'\n';
}
