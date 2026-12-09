// Offline replay only: no ROS node, actions, sensor subscriptions or motion.
#include "hb_robot_perception/profile_clustering.hpp"
#include "hb_robot_perception/profile_library.hpp"
#include <fstream>
#include <iostream>
#include <chrono>
int main(int argc,char** argv) {
    using namespace hb_perception;
    if (argc<2 || (argc-2)%3) return 2;
    std::ifstream file(argv[1]);auto cloud=std::make_shared<PointCloud>();PointT p;
    while (file>>p.x>>p.y>>p.z) cloud->push_back(p);
    std::vector<Eigen::Vector3f> cameras;
    for (int i=2;i<argc;i+=3) cameras.emplace_back(std::stof(argv[i]),std::stof(argv[i+1]),std::stof(argv[i+2]));
    MultiSectionConfig config;config.coarse_points_per_section=48;config.refine_top_n=5;
    const auto start=std::chrono::steady_clock::now();
    const auto fit=fitProfileClusters(cloud,.0025,cameras,
        ProfileLibrary::select({"IPN","IPE","HEA","HEB"},{},""),ProfileMatcher(),config,{}, {},
        [](const std::string& text){std::cout<<text<<std::endl;});
    if (!fit) return 3;
    std::cout<<"FINAL profile="<<fit->fit.matches.front().profile.name
        <<" components="<<fit->selected_components<<" rms_mm="<<1000*fit->fit.matches.front().rms_dist
        <<" elapsed_s="<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<std::endl;
}
