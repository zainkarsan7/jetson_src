#pragma once

#include "hb_robot_perception/observation_buffer.hpp"
#include "hb_robot_perception/perception_types.hpp"
#include "hb_robot_perception/observation_registrar.hpp"
#include <mutex>
#include <vector>
#include <optional>
#include <cstddef>
#include <memory>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace hb_perception{

    struct SceneIntegrationConfig {
        RegistrationConfig registration;
        float fusion_voxel_m = 0.005f;
        float registration_voxel_m = 0.005f;
    };
    struct SceneIntegrationReport {
        RegistrationResult registration;
        bool seed = false;
        std::size_t raw_points = 0;
        PointCloud::ConstPtr projected, input, registered, target;
        Eigen::Isometry3d raw_camera_pose = Eigen::Isometry3d::Identity();
        Eigen::Vector3f projected_centroid = Eigen::Vector3f::Zero();
        double elapsed_ms = 0.0;
    };

    class SceneModel{
        public:

        using PointT = pcl::PointXYZRGB;
        using PointCloud = pcl::PointCloud<PointT>;

            explicit SceneModel(const SceneIntegrationConfig& config = {});
            
            /**
             * transform the depth map to point cloud
             */
            // SceneModel::PointCloud::Ptr observationToCloud(const Observation& ob, double depth_range)const;

            /**
             * add an observation, convert it to a point cloud
             * maybe need to transform but i dont think so
             * return false if cant be done
             */
            bool addObservation(Observation ob, double depth_range,
                                SceneIntegrationReport* report = nullptr);
            /**
             * voxel downsize the scene_cloud
             */
            void downsample(float leafsize);

            /*get all the observations*/
            std::vector<Observation> observations() const;
            /*remove all observations*/
            void clear();
            /*get number of observations*/
            std::size_t observationCount() const;
            /*get number of points in cloud*/
            std::size_t pointCount() const;
            /*return the current point cloud*/
            PointCloud::Ptr cloud() const;

        private:

            mutable std::mutex scene_mutex;
            PointCloud::Ptr scene_cloud_;
            ObservationBuffer observation_buffer_;
            ObservationRegistrar registrar_;
            SceneIntegrationConfig config_;

            
    };

}
