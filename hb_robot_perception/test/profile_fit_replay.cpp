// Offline XYZ replay: never creates a ROS node, subscriber or action client.
#include "hb_robot_perception/profile_multisection.hpp"
#include "hb_robot_perception/profile_library.hpp"
#include <fstream>
#include <iostream>
#include <chrono>
int main(int argc,char** argv) {
    using namespace hb_perception;
    if (argc<2 || (argc-2)%3) return 2;
    std::ifstream file(argv[1]);auto cloud=std::make_shared<PointCloud>();PointT point;
    while (file>>point.x>>point.y>>point.z) cloud->push_back(point);
    std::vector<Eigen::Vector3f> cameras;
    for (int i=2;i<argc;i+=3) cameras.emplace_back(std::stof(argv[i]),std::stof(argv[i+1]),std::stof(argv[i+2]));
    auto workpiece=WorkpieceExtractor().extract(cloud,0.0025f);
    if (!workpiece) return 3;
    const auto begin=std::chrono::steady_clock::now();
    ProfileMatcher matcher;
    const auto fit=fitProfileSections(*workpiece,cameras,{*ProfileLibrary::find("IPN_160")},matcher);
    if (!fit) return 4;
    const auto& best=fit->matches.front();
    const auto pose=matcher.makeProfilePose(fit->section,best);
    std::cout<<"FIT rms_mm="<<1000*best.rms_dist<<" cost_mm="<<1000*best.fit_cost<<" inliers="<<best.inlier_fraction
        <<" sections="<<fit->sections.size()<<" max_shift_mm="<<1000*fit->max_translation_m
        <<" max_rotation_deg="<<fit->max_rotation_rad*180/M_PI<<" normal_axis="<<fit->used_normal_axis
        <<" seconds="<<std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count()<<'\n';
    std::cout<<"POSE\n"<<pose.matrix()<<'\n';
    for (const auto& surface:fit->surfaces)
        std::cout<<"SURFACE "<<surface.boundary_index<<" n="<<surface.points<<" visible="<<surface.visible
            <<" signed_mm="<<1000*surface.signed_mean_m<<" rms_mm="<<1000*surface.rms_m
            <<" normal_deg="<<surface.normal_error_deg<<'\n';
    return 0;
}
