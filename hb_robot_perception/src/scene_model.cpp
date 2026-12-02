#include "hb_robot_perception/scene_model.hpp"
#include <chrono>
#include <stdexcept>
#include <pcl/common/centroid.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <tf2_eigen/tf2_eigen.hpp>

namespace hb_perception {
namespace {
PointCloud::Ptr voxel(const PointCloud::ConstPtr& cloud, float leaf) {
    auto out=std::make_shared<PointCloud>();
    pcl::VoxelGrid<PointT> filter;
    filter.setInputCloud(cloud); filter.setLeafSize(leaf,leaf,leaf); filter.filter(*out);
    return out;
}
}
SceneModel::SceneModel(const SceneIntegrationConfig& config)
    : scene_cloud_(std::make_shared<PointCloud>()), registrar_(config.registration), config_(config) {
    if (!std::isfinite(config.fusion_voxel_m) || config.fusion_voxel_m<=0 ||
        !std::isfinite(config.registration_voxel_m) || config.registration_voxel_m<=0)
        throw std::invalid_argument("Scene voxel sizes must be finite and positive");
}

bool SceneModel::addObservation(Observation ob, double depth_range, SceneIntegrationReport* report) {
    const auto begin=std::chrono::steady_clock::now();
    SceneIntegrationReport diagnostics;
    diagnostics.raw_camera_pose=tf2::transformToEigen(ob.camera_pose);
    const auto finish=[&](bool accepted) {
        diagnostics.elapsed_ms=std::chrono::duration<double,std::milli>(
            std::chrono::steady_clock::now()-begin).count();
        if (report) *report=diagnostics;
        return accepted;
    };
    auto camera=observationToCloud(ob,depth_range);
    if (!camera || camera->empty()) {
        diagnostics.registration.reason="empty depth projection"; return finish(false);
    }
    diagnostics.raw_points=camera->size();
    auto projected=std::make_shared<PointCloud>();
    pcl::transformPointCloud(*camera,*projected,diagnostics.raw_camera_pose.matrix().cast<float>());
    auto filtered=std::make_shared<PointCloud>();
    pcl::StatisticalOutlierRemoval<PointT> sor;
    sor.setInputCloud(projected); sor.setMeanK(20); sor.setStddevMulThresh(1.0); sor.filter(*filtered);
    // Fine fusion preserves thin walls; only ICP search uses the coarser grid.
    auto fine=voxel(filtered,config_.fusion_voxel_m);
    if (fine->empty()) {diagnostics.registration.reason="empty filtered projection"; return finish(false);}
    diagnostics.projected=projected; // Raw TF projection, before filtering/ICP.
    diagnostics.input=fine;
    Eigen::Vector4f center; pcl::compute3DCentroid(*fine,center);
    diagnostics.projected_centroid=center.head<3>();
    auto registered=std::make_shared<PointCloud>(*fine);
    {
        std::lock_guard<std::mutex> lock(scene_mutex);
        if (!scene_cloud_->empty()) {
            auto source=voxel(fine,config_.registration_voxel_m);
            diagnostics.input=source;
            auto target=voxel(scene_cloud_,config_.registration_voxel_m);
            diagnostics.target=target;
            diagnostics.registration=registrar_.registerCloud(*source,*target);
            // Expose a rejected candidate without contaminating fusion.
            if (diagnostics.registration.correction.allFinite())
                pcl::transformPointCloud(*fine,*registered,diagnostics.registration.correction);
            diagnostics.registered=registered;
            if (!diagnostics.registration.accepted) return finish(false);
            // Camera origins and points must share the corrected coordinates.
            const Eigen::Isometry3d corrected_camera=Eigen::Isometry3d(
                diagnostics.registration.correction.cast<double>())*diagnostics.raw_camera_pose;
            const auto corrected=tf2::eigenToTransform(corrected_camera);
            ob.camera_pose.transform=corrected.transform;
        } else {
            diagnostics.seed=true;
            diagnostics.registration.accepted=true;
            diagnostics.registration.reason="first observation anchors fusion";
            diagnostics.registered=registered;
        }
        *scene_cloud_+=*registered;
        scene_cloud_=voxel(scene_cloud_,config_.fusion_voxel_m);
    }
    observation_buffer_.addObservation(ob);
    return finish(true);
}
void SceneModel::downsample(float leafsize) {
    std::lock_guard<std::mutex> lock(scene_mutex); scene_cloud_=voxel(scene_cloud_,leafsize);
}
void SceneModel::clear() {
    observation_buffer_.clear(); std::lock_guard<std::mutex> lock(scene_mutex); scene_cloud_->clear();
}
std::vector<Observation> SceneModel::observations() const {return observation_buffer_.observations();}
SceneModel::PointCloud::Ptr SceneModel::cloud() const {
    std::lock_guard<std::mutex> lock(scene_mutex); return std::make_shared<PointCloud>(*scene_cloud_);
}
std::size_t SceneModel::observationCount() const {return observation_buffer_.size();}
std::size_t SceneModel::pointCount() const {
    std::lock_guard<std::mutex> lock(scene_mutex); return scene_cloud_->size();
}
} // namespace hb_perception
