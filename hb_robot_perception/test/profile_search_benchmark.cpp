// Synthetic weighted multi-section workload; no ROS nodes or robot connections.
#include "hb_robot_perception/profile_search.hpp"
#include "hb_robot_perception/profile_library.hpp"
#include <chrono>
#include <iostream>
using namespace hb_perception;
int main() {
    const auto truth=ProfileLibrary::find("IPN_160").value();
    SectionModel full,coarse;
    for (int slice=0;slice<5;++slice) for (int i=0;i<204;++i) {
        const auto& line=std::get<LineSegment2D>(truth.boundary[(i*12)/204]);
        const float fraction=float(i%17)/16;
        const Eigen::Matrix2f rotation=Eigen::Rotation2Df(.061f).toRotationMatrix();
        const Eigen::Vector2f p=rotation*(line.a+fraction*(line.b-line.a))+Eigen::Vector2f(.0137f,-.0092f);
        const Eigen::Vector2f d=(line.b-line.a).normalized();
        full.points_2d.push_back(p);full.normals_2d.push_back(rotation*Eigen::Vector2f(-d.y(),d.x()));
        full.point_weights.push_back(1.0f/204);
        if (i%4==0) {
            coarse.points_2d.push_back(p);coarse.normals_2d.push_back(full.normals_2d.back());
            coarse.point_weights.push_back(1.0f/51);
        }
    }
    ProfileMatcher matcher;const auto profiles=ProfileLibrary::flangedProfiles();
    const auto start=std::chrono::steady_clock::now();
    const auto exhaustive=matcher.match(full,profiles);
    const auto middle=std::chrono::steady_clock::now();
    const auto staged=searchProfiles(full,coarse,profiles,matcher,5);
    const auto finish=std::chrono::steady_clock::now();
    std::cout<<"PROFILE_BENCHMARK candidates="<<profiles.size()<<" full_points="<<full.points_2d.size()
        <<" coarse_points="<<coarse.points_2d.size()<<" exhaustive_s="<<std::chrono::duration<double>(middle-start).count()
        <<" staged_s="<<std::chrono::duration<double>(finish-middle).count()
        <<" exhaustive_best="<<exhaustive.front().profile.name<<" staged_best="<<staged.matches.front().profile.name
        <<" exhaustive_rms_mm="<<1000*exhaustive.front().rms_dist<<" staged_rms_mm="<<1000*staged.matches.front().rms_dist<<'\n';
    return exhaustive.front().profile.name=="IPN_160" && staged.matches.front().profile.name=="IPN_160" ? 0:1;
}
