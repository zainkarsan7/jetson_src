// Copyright (c) 2026. Licensed under the MIT License.
#include "azure_kinect_ros2_driver_codex/rgb_ir_correction.h"
#include <gtest/gtest.h>
#include <k4a/k4a.hpp>
#include <opencv2/core.hpp>
#include <cstring>
#include <fstream>
#include <limits>
#include <cstdlib>
#include <iostream>
#include <algorithm>
#include <array>
#include <stdexcept>
#include <vector>

using namespace azure_kinect_ros2_driver_codex;
namespace
{
const std::string candidate = CORRECTION_FIXTURE;
k4a_calibration_t factoryCalibration()
{
  // Recorded SDK intrinsics, including non-zero rational distortion. The SDK
  // primitive is tested below against an independent OpenCV projection.
  cv::FileStorage f(candidate, cv::FileStorage::READ);
  k4a_calibration_t c{};
  c.depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;
  c.color_resolution = K4A_COLOR_RESOLUTION_720P;
  for (auto name : {"depth", "rgb"})
  {
    auto& camera = std::string(name) == "depth" ? c.depth_camera_calibration : c.color_camera_calibration;
    camera.resolution_width = int(f[std::string(name) + "_width"]);
    camera.resolution_height = int(f[std::string(name) + "_height"]);
    camera.intrinsics.type = K4A_CALIBRATION_LENS_DISTORTION_MODEL_BROWN_CONRADY;
    camera.intrinsics.parameter_count = 14;
    camera.metric_radius = 1.7f;
    std::vector<double> v; f[std::string(name) + "_intrinsics"] >> v;
    auto& p = camera.intrinsics.parameters.param;
    p.fx=v[0]; p.fy=v[1]; p.cx=v[2]; p.cy=v[3];
    p.k1=v[4]; p.k2=v[5]; p.p1=v[6]; p.p2=v[7];
    p.k3=v[8]; p.k4=v[9]; p.k5=v[10]; p.k6=v[11]; p.metric_radius=1.7f;
  }
  std::vector<double> r,t;
  f["factory_rgb_from_depth_rotation"] >> r;
  f["factory_rgb_from_depth_translation_m"] >> t;
  tf2::Transform rgb_from_depth(tf2::Matrix3x3(r[0],r[1],r[2],r[3],r[4],r[5],r[6],r[7],r[8]),
                              tf2::Vector3(t[0],t[1],t[2]));
  std::array<tf2::Transform, K4A_CALIBRATION_TYPE_NUM> depth_from_sensor;
  for (auto& transform : depth_from_sensor) transform.setIdentity();
  depth_from_sensor[K4A_CALIBRATION_TYPE_COLOR] = rgb_from_depth.inverse();
  tf2::Quaternion q; q.setRPY(.03,-.02,.07);
  depth_from_sensor[K4A_CALIBRATION_TYPE_ACCEL] = tf2::Transform(q,tf2::Vector3(.012,.03,-.005));
  depth_from_sensor[K4A_CALIBRATION_TYPE_GYRO] = tf2::Transform(q,tf2::Vector3(.011,.03,-.004));
  for (int s=0;s<K4A_CALIBRATION_TYPE_NUM;++s) for (int target=0;target<K4A_CALIBRATION_TYPE_NUM;++target)
    c.extrinsics[s][target]=sdkExtrinsics(depth_from_sensor[target].inverse()*depth_from_sensor[s]);
  c.depth_camera_calibration.extrinsics=sdkExtrinsics(tf2::Transform::getIdentity());
  c.color_camera_calibration.extrinsics=sdkExtrinsics(rgb_from_depth);
  return c;
}
void expectTransform(const tf2::Transform& a,const tf2::Transform& b,double eps=2e-7)
{
  for(int i=0;i<3;++i) {
    EXPECT_NEAR(a.getOrigin()[i],b.getOrigin()[i],eps);
    for(int j=0;j<3;++j) EXPECT_NEAR(a.getBasis()[i][j],b.getBasis()[i][j],eps);
  }
}
}
TEST(RgbIrCorrection, DisabledIsByteIdentical)
{
  auto c=factoryCalibration(), old=c;
  EXPECT_TRUE(applyRgbIrCorrection(c, "").id.empty());
  EXPECT_EQ(0,std::memcmp(&old,&c,sizeof(c)));
}
TEST(RgbIrCorrection, PreservesRgbHandEyeAndImusAndIntrinsics)
{
  auto c=factoryCalibration(), old=c;
  auto result=applyRgbIrCorrection(c,candidate);
  EXPECT_FALSE(result.id.empty());
  tf2::Quaternion q; q.setRPY(.2,.6,-1.1);
  const tf2::Transform base_from_depth(q,tf2::Vector3(.2,-.3,.7));
  const auto base_from_corrected_depth=base_from_depth*result.depth_anchor_delta;
  for(auto s:{K4A_CALIBRATION_TYPE_COLOR,K4A_CALIBRATION_TYPE_ACCEL,K4A_CALIBRATION_TYPE_GYRO})
    expectTransform(base_from_depth*sdkTransform(old.extrinsics[s][K4A_CALIBRATION_TYPE_DEPTH]),
      base_from_corrected_depth*sdkTransform(c.extrinsics[s][K4A_CALIBRATION_TYPE_DEPTH]));
  EXPECT_EQ(0,std::memcmp(&old.color_camera_calibration,&c.color_camera_calibration,sizeof(k4a_calibration_camera_t)));
  EXPECT_EQ(0,std::memcmp(&old.depth_camera_calibration.intrinsics,&c.depth_camera_calibration.intrinsics,
                        sizeof(k4a_calibration_intrinsics_t)));
  EXPECT_NEAR(c.extrinsics[K4A_CALIBRATION_TYPE_DEPTH][K4A_CALIBRATION_TYPE_COLOR].translation[2],-4.59153173,1e-5);
  // Inverses, closure of every sensor triangle, and common-reference camera fields.
  for(int a=0;a<K4A_CALIBRATION_TYPE_NUM;++a) for(int b=0;b<K4A_CALIBRATION_TYPE_NUM;++b) {
    expectTransform(sdkTransform(c.extrinsics[a][b])*sdkTransform(c.extrinsics[b][a]),tf2::Transform::getIdentity());
    for(int d=0;d<K4A_CALIBRATION_TYPE_NUM;++d)
      expectTransform(sdkTransform(c.extrinsics[b][d])*sdkTransform(c.extrinsics[a][b]),sdkTransform(c.extrinsics[a][d]));
  }
  expectTransform(sdkTransform(c.color_camera_calibration.extrinsics)*
      sdkTransform(c.depth_camera_calibration.extrinsics).inverse(),
      sdkTransform(c.extrinsics[K4A_CALIBRATION_TYPE_DEPTH][K4A_CALIBRATION_TYPE_COLOR]));
  // Correction must survive transformation to base, rather than cancel in TF.
  const tf2::Vector3 point(.03,.04,.6);
  const auto original=base_from_depth*point;
  const auto corrected=base_from_corrected_depth*point;
  EXPECT_GT((original-corrected).length(),.005);
}
TEST(RgbIrCorrection, SdkUnprojectionUsesCorrectedExtrinsicsOnce)
{
  auto c=factoryCalibration(); applyRgbIrCorrection(c,candidate);
  for(float u:{120.f,320.f,500.f}) for(float v:{150.f,290.f,410.f}) {
    k4a_float2_t pixel;pixel.xy.x=u;pixel.xy.y=v;
    k4a_float3_t native,rgb;int valid=0;
    ASSERT_EQ(K4A_RESULT_SUCCEEDED,k4a_calibration_2d_to_3d(&c,&pixel,700,K4A_CALIBRATION_TYPE_DEPTH,K4A_CALIBRATION_TYPE_DEPTH,&native,&valid));
    ASSERT_TRUE(valid);
    ASSERT_EQ(K4A_RESULT_SUCCEEDED,k4a_calibration_2d_to_3d(&c,&pixel,700,K4A_CALIBRATION_TYPE_DEPTH,K4A_CALIBRATION_TYPE_COLOR,&rgb,&valid));
    ASSERT_TRUE(valid);
    const auto expected=sdkTransform(c.extrinsics[K4A_CALIBRATION_TYPE_DEPTH][K4A_CALIBRATION_TYPE_COLOR]) *
      tf2::Vector3(native.xyz.x*.001,native.xyz.y*.001,native.xyz.z*.001);
    EXPECT_NEAR(rgb.xyz.x*.001,expected.x(),1e-6);
    EXPECT_NEAR(rgb.xyz.y*.001,expected.y(),1e-6);
    EXPECT_NEAR(rgb.xyz.z*.001,expected.z(),1e-6);
  }
}
TEST(RgbIrCorrection, WrongCameraOrModeCannotSilentlyActivate)
{
  auto c=factoryCalibration();c.color_camera_calibration.intrinsics.parameters.param.fx+=1;
  auto old=c;EXPECT_THROW(applyRgbIrCorrection(c,candidate),std::invalid_argument);
  EXPECT_EQ(0,std::memcmp(&old,&c,sizeof(c)));
  c=factoryCalibration();c.depth_mode=K4A_DEPTH_MODE_WFOV_UNBINNED;
  EXPECT_THROW(applyRgbIrCorrection(c,candidate),std::invalid_argument);
  c=factoryCalibration();c.extrinsics[0][1].translation[0]+=1;
  EXPECT_THROW(applyRgbIrCorrection(c,candidate),std::invalid_argument);
  EXPECT_THROW(applyRgbIrCorrection(c,"/missing-correction.yml"),std::exception);
}
TEST(RgbIrCorrection, SavedNativeCapturesMatchIndependentDiagnostic)
{
  const char* path=std::getenv("RGB_IR_REPLAY_INPUT");
  if(!path) GTEST_SKIP()<<"Set RGB_IR_REPLAY_INPUT to the saved-capture replay fixture";
  std::ifstream input(path);ASSERT_TRUE(input.good());
  auto factory=factoryCalibration(),corrected=factory;
  applyRgbIrCorrection(corrected,candidate);
  std::size_t count=0;double worst=0,sum=0;
  float u,v,z;
  while(input>>u>>v>>z) {
    k4a_float2_t pixel;pixel.xy.x=u;pixel.xy.y=v;
    for(const auto* c:{&factory,&corrected}) {
      double x,y,zexpected;ASSERT_TRUE(bool(input>>x>>y>>zexpected));
      k4a_float3_t actual;int valid=0;
      ASSERT_EQ(K4A_RESULT_SUCCEEDED,k4a_calibration_2d_to_3d(c,&pixel,z*1000,
          K4A_CALIBRATION_TYPE_DEPTH,K4A_CALIBRATION_TYPE_COLOR,&actual,&valid));
      ASSERT_TRUE(valid);
      const double error=(tf2::Vector3(actual.xyz.x*.001,actual.xyz.y*.001,actual.xyz.z*.001)-
                          tf2::Vector3(x,y,zexpected)).length();
      worst=std::max(worst,error);sum+=error;++count;
    }
  }
  EXPECT_GT(count,1000u);EXPECT_LT(worst,.0001);
  std::cout<<"Saved native replay points="<<count<<" max_xyz_difference_mm="<<worst*1000
           <<" mean_xyz_difference_mm="<<sum/count*1000<<'\n';
}
TEST(RgbIrCorrection, SavedDepthRunsThroughRealSdkAlignment)
{
  const char* input_path=std::getenv("RGB_IR_NATIVE_IMAGE");
  const char* output_prefix=std::getenv("RGB_IR_ALIGNED_OUTPUT");
  if(!input_path || !output_prefix) GTEST_SKIP()<<"Optional real SDK image-alignment replay (requires SDK graphics runtime)";
  auto c=factoryCalibration();
  auto depth=k4a::image::create(K4A_IMAGE_FORMAT_DEPTH16,640,576,1280);
  std::ifstream input(input_path,std::ios::binary);
  ASSERT_TRUE(bool(input.read(reinterpret_cast<char*>(depth.get_buffer()),depth.get_size())));
  for(const auto mode:{"factory","corrected"}) {
    if(std::string(mode)=="corrected") applyRgbIrCorrection(c,candidate);
    k4a::transformation transformation(c);
    auto aligned=k4a::image::create(K4A_IMAGE_FORMAT_DEPTH16,1280,720,2560);
    ASSERT_NO_THROW(transformation.depth_image_to_color_camera(depth,&aligned));
    std::ofstream out(std::string(output_prefix)+"_"+mode+".bin",std::ios::binary);
    ASSERT_TRUE(bool(out.write(reinterpret_cast<const char*>(aligned.get_buffer()),aligned.get_size())));
    const auto* pixels=reinterpret_cast<const uint16_t*>(aligned.get_buffer());
    EXPECT_GT(std::count_if(pixels,pixels+1280*720,[](auto z){return z>0;}),10000);
  }
}
