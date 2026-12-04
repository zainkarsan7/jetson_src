#include <gtest/gtest.h>
#include "hb_robot_perception/rgbd_cloud_conversion.hpp"
#include <opencv2/calib3d.hpp>

namespace {
sensor_msgs::msg::CameraInfo camera() {
  sensor_msgs::msg::CameraInfo i;
  i.width=1280;i.height=720;
  i.k={608.9832763671875,0,640.851806640625,0,609.0643310546875,369.2041320800781,0,0,1};
  i.distortion_model="rational_polynomial";
  i.d={.09108368307352066,-2.5290956497192383,.00046168884728103876,-.0008212794200517237,
       1.7366060018539429,-.023102279752492905,-2.334582567214966,1.6425261497497559};
  return i;
}
}
TEST(RgbdProjection, RationalModelMatchesOpenCvAndCrop) {
  const auto info=camera();
  const auto full=hb_perception::rawCameraRays(info);
  EXPECT_EQ(full,hb_perception::rawCameraRays(info));
  auto cropped=info;cropped.width=640;cropped.height=360;cropped.k[2]-=320;cropped.k[5]-=180;
  const auto rays=hb_perception::rawCameraRays(cropped);
  hb_perception::RawCameraProjection model(cropped);
  double max_pinhole_error=0;
  for(int v=0;v<360;v+=31) for(int u=0;u<640;u+=37) {
    const auto ray=rays->ray(u,v);
    ASSERT_TRUE(ray.allFinite());
    EXPECT_LT((ray-full->ray(u+320,v+180)).norm(),1e-7);
    std::vector<cv::Point3d> xyz{{ray.x()*.7,ray.y()*.7,.7}};
    std::vector<cv::Point2d> uv;
    cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),cv::Matx33d(cropped.k.data()),cropped.d,uv);
    EXPECT_NEAR(uv[0].x,u,1e-4);EXPECT_NEAR(uv[0].y,v,1e-4);
    EXPECT_LT((model.project(ray)-Eigen::Vector2d(uv[0].x,uv[0].y)).norm(),1e-9);
    const Eigen::Vector3d pinhole((u-cropped.k[2])/cropped.k[0],(v-cropped.k[5])/cropped.k[4],1);
    max_pinhole_error=std::max(max_pinhole_error,(pinhole-ray).norm()*.7);
  }
  EXPECT_GT(max_pinhole_error,.001);  // This fixture must exercise distortion.
}
TEST(RgbdProjection, ZeroDistortionAndCacheInvalidation) {
  auto i=camera();i.width=20;i.height=12;i.k={100,0,10,0,100,6,0,0,1};i.d.clear();
  auto a=hb_perception::rawCameraRays(i);
  EXPECT_NEAR(a->ray(0,0).x(),-.1,1e-8);
  i.k[2]+=1;
  auto b=hb_perception::rawCameraRays(i);EXPECT_NE(a,b);
  EXPECT_NEAR(b->ray(0,0).x(),-.11,1e-8);
  EXPECT_NEAR(a->ray(0,0).x(),-.1,1e-8); // Old table retained while in use.
  i.d={.1,0,0,0,0};i.distortion_model="plumb_bob";
  auto c=hb_perception::rawCameraRays(i);EXPECT_NE(c,b);
  i.d[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(hb_perception::rawCameraRays(i),std::invalid_argument);
  i.d={.1};i.distortion_model="equidistant";
  EXPECT_THROW(hb_perception::rawCameraRays(i),std::invalid_argument);
}
TEST(RgbdProjection, BothCloudConvertersAgreeAndDepthUnitsArePreserved) {
  auto i=std::make_shared<sensor_msgs::msg::CameraInfo>(camera());
  i->width=8;i->height=4;i->k[2]-=320;i->k[5]-=180;
  auto rgb=std::make_shared<sensor_msgs::msg::Image>();
  rgb->width=8;rgb->height=4;rgb->encoding="bgra8";rgb->step=40;rgb->data.resize(160,120);
  auto depth=std::make_shared<sensor_msgs::msg::Image>();
  depth->width=8;depth->height=4;depth->encoding="32FC1";depth->step=40;depth->data.resize(160);
  for(unsigned v=0;v<4;++v) for(unsigned u=0;u<8;++u) {
    float z=.7f;std::memcpy(depth->data.data()+v*40+u*4,&z,4);
  }
  hb_perception::Observation ob;ob.rgb=rgb;ob.depth_to_rgb=depth;ob.rgb_camera_info=i;
  const auto validated=hb_perception::validatedRGBDCloud(ob,1);
  const auto legacy=hb_perception::observationToCloud(ob,1);
  ASSERT_EQ(validated->size(),32u);ASSERT_EQ(legacy->size(),32u);
  depth->encoding="16UC1";depth->is_bigendian=1;
  for(unsigned v=0;v<4;++v) for(unsigned u=0;u<8;++u) {
    depth->data[v*40+u*2]=2;depth->data[v*40+u*2+1]=188; // 700 mm, big endian, padded rows
  }
  const auto mm=hb_perception::validatedRGBDCloud(ob,1);
  ASSERT_EQ(mm->size(),32u);
  for(std::size_t n=0;n<32;++n) {
    EXPECT_LT((validated->at(n).getVector3fMap()-legacy->at(n).getVector3fMap()).norm(),1e-7);
    EXPECT_LT((validated->at(n).getVector3fMap()-mm->at(n).getVector3fMap()).norm(),1e-6);
    EXPECT_NEAR(mm->at(n).z,.7,1e-6);
  }
  depth->data.resize(3);
  EXPECT_THROW(hb_perception::validatedRGBDCloud(ob,1),std::invalid_argument);
}
