#include <gtest/gtest.h>
#include <thread>
#include "hb_robot_skills/kerf_depth_profile.hpp"
#include "hb_robot_skills/kerf_diagnostics.hpp"
#include "hb_robot_skills/motion/cut_inspection.hpp"
#include "hb_robot_perception/profile_library.hpp"

TEST(KerfDepthProfile, CenterStationPerFeatureAndWebNormalization) {
  auto p=hb_perception::ProfileLibrary::makeIPN("test",0.2,0.1,0.006,0.01);
  auto stations=hb_robot_skills::motion::inspectionStations(p,Eigen::Isometry3d::Identity(),
      0.025,0.3,Eigen::Matrix3d::Identity(),true);
  ASSERT_EQ(stations.size(),p.cut_features.size());
  for (size_t i=0;i<stations.size();++i) {
    const auto& f=p.cut_features[i];
    EXPECT_NEAR((stations[i].target.head<2>()-(f.start+f.end).cast<double>()/2).norm(),0,1e-7);
    hb_robot_skills::FeatureCoordinates c(f);
    EXPECT_NEAR(c.s(c.start),0,1e-9); EXPECT_NEAR(c.s(c.end),1,1e-9);
    EXPECT_NEAR(c.depth(c.start+c.inward*0.01),0.01,1e-9);
    if (f.type==hb_perception::ProfileCutFeatureType::Web) {
      EXPECT_NEAR(c.length,(f.end-f.start).norm()-0.025,1e-7);
      EXPECT_LT(c.s(Eigen::Vector3d(f.start.x(),f.start.y(),0)),0);
    }
  }
}

TEST(KerfDepthProfile, DenseRaysScopeAndMissingDepth) {
  auto p=hb_perception::ProfileLibrary::makeIPN("test",0.2,0.1,0.006,0.01);
  const auto f=std::find_if(p.cut_features.begin(),p.cut_features.end(),[](const auto& x) {
    return x.name=="right_web";
  });
  ASSERT_NE(f,p.cut_features.end());
  hb_robot_skills::FeatureCoordinates c(*f);
  // Optical +Z looks along inward normal; optical +X runs along the feature.
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
  pose.translation()=(c.start+c.end)/2-0.3*c.inward;
  pose.linear().col(2)=c.inward;
  pose.linear().col(0)=(c.end-c.start).normalized();
  pose.linear().col(1)=pose.linear().col(2).cross(pose.linear().col(0));
  hb_perception::Observation ob;
  ob.camera_pose.transform=tf2::eigenToTransform(pose).transform;
  auto info=std::make_shared<sensor_msgs::msg::CameraInfo>();
  info->width=160;info->height=60;info->k={250,0,80,0,250,30,0,0,1};
  ob.rgb_camera_info=info;
  cv::Mat rgb(60,160,CV_8UC3,cv::Scalar(0,0,0)), depth(60,160,CV_32FC1,cv::Scalar(0));
  ob.rgb=cv_bridge::CvImage(std_msgs::msg::Header(),"rgb8",rgb).toImageMsg();
  ob.depth_to_rgb=cv_bridge::CvImage(std_msgs::msg::Header(),"32FC1",depth).toImageMsg();
  hb_robot_skills::KerfRayConfig config;
  auto evidence=hb_robot_skills::initializeEvidence(p,{f->name},config);
  auto out=hb_robot_skills::featureDepthProfile(p,f->name,ob,Eigen::Isometry3d::Identity(),config,0.015,1,evidence);
  ASSERT_GT(out.s.size(),100u);
  for(size_t i=0;i<out.s.size();++i) {
    EXPECT_GE(out.s[i],0);EXPECT_LE(out.s[i],1);
    EXPECT_EQ(out.classification[i],0); EXPECT_TRUE(std::isnan(out.measured_depth_m[i]));
  }
  // A real return behind the modeled web can give OPEN only within the slit.
  depth.setTo(0.32);
  ob.depth_to_rgb=cv_bridge::CvImage(std_msgs::msg::Header(),"32FC1",depth).toImageMsg();
  out=hb_robot_skills::featureDepthProfile(p,f->name,ob,Eigen::Isometry3d::Identity(),config,0.015,1,evidence);
  size_t open=0;
  for(size_t i=0;i<out.s.size();++i) if(out.classification[i]==1) {++open;EXPECT_TRUE(out.within_kerf[i]);}
  EXPECT_GT(open,0u);
  EXPECT_LT(open,out.s.size());
}

namespace {
struct KerfFixture {
  hb_perception::ProfileModel model=hb_perception::ProfileLibrary::makeIPN("test",0.2,0.1,0.006,0.01);
  hb_perception::Observation ob;
  Eigen::Isometry3d world_from_cut=Eigen::Isometry3d::Identity(),cut_from_camera=world_from_cut;
  KerfFixture(float measured_depth) {
    const auto it=std::find_if(model.cut_features.begin(),model.cut_features.end(),
        [](const auto& x){return x.name=="right_web";});
    hb_robot_skills::FeatureCoordinates c(*it);
    cut_from_camera.translation()=(c.start+c.end)/2-.3*c.inward;
    cut_from_camera.linear().col(2)=c.inward;
    cut_from_camera.linear().col(0)=(c.end-c.start).normalized();
    cut_from_camera.linear().col(1)=cut_from_camera.linear().col(2).cross(cut_from_camera.linear().col(0));
    world_from_cut.translation()=Eigen::Vector3d(.4,-.2,.8);
    world_from_cut.linear()=Eigen::AngleAxisd(.4,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    ob.camera_pose=tf2::eigenToTransform(world_from_cut*cut_from_camera);
    auto info=std::make_shared<sensor_msgs::msg::CameraInfo>();
    info->width=160;info->height=60;info->k={250,0,80,0,250,30,0,0,1};ob.rgb_camera_info=info;
    ob.rgb=cv_bridge::CvImage(std_msgs::msg::Header(),"rgb8",cv::Mat(60,160,CV_8UC3,cv::Scalar(0,0,0))).toImageMsg();
    setDepth(measured_depth);
  }
  void setDepth(float depth) {
    ob.depth_to_rgb=cv_bridge::CvImage(std_msgs::msg::Header(),"32FC1",
        cv::Mat(60,160,CV_32FC1,cv::Scalar(depth))).toImageMsg();
  }
};
}

TEST(KerfDiagnostics, TraceShowsActualProjectedPixelAndSharedBinEndpoints) {
  using namespace hb_robot_skills;
  KerfFixture fixture(0);KerfRayConfig config;
  auto plain=initializeEvidence(fixture.model,{"right_web"},config),traced=plain;
  std::vector<KerfRayTrace> rays;
  accumulateKerfEvidence(plain,fixture.model,fixture.ob,fixture.world_from_cut,config);
  accumulateKerfEvidence(traced,fixture.model,fixture.ob,fixture.world_from_cut,config,{},
      [&](const auto& ray){rays.push_back(ray);});
  EXPECT_EQ(plain,traced);ASSERT_EQ(rays.size(),3*traced.segments.size());
  for(size_t i=0;i<rays.size();++i) {
    const auto& r=rays[i];const Eigen::Vector3d p=fixture.cut_from_camera.inverse()*r.target;
    EXPECT_EQ(r.u,std::lround(250*p.x()/p.z()+80));EXPECT_EQ(r.v,std::lround(250*p.y()/p.z()+30));
    EXPECT_EQ(r.kind,RayEvidence::UNKNOWN);EXPECT_EQ(r.reason,KerfRayReason::INVALID_DEPTH);
    if(i%3==2 && i+1<rays.size()) {
      EXPECT_EQ(r.u,rays[i+1].u);EXPECT_EQ(r.v,rays[i+1].v);
      EXPECT_DOUBLE_EQ(r.s,rays[i+1].s);
    }
  }
}

TEST(KerfProjection, CorrectedFrameAndRecutIntervalApplyWebTrimExactlyOnce) {
  using namespace hb_robot_skills;
  KerfFixture fixture(0);
  const Eigen::Isometry3d nominal=fixture.world_from_cut;
  Eigen::Isometry3d correction=Eigen::Isometry3d::Identity();
  correction.translation()=Eigen::Vector3d(.012,-.008,.004);
  correction.linear()=Eigen::AngleAxisd(.08,Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Isometry3d corrected=correction*nominal;
  hb_robot_interfaces::msg::CutLocalContext context;context.context_id="executed";
  context.correction=tf2::eigenToTransform(correction).transform;
  hb_robot::recovery::Interval interval;interval.segment_id="right_web";interval.s0=.2;interval.s1=.4;
  const auto geometry=kerfProjectionGeometry(corrected,context,"recut",42,{interval});
  EXPECT_TRUE(geometry.nominal.matrix().isApprox(nominal.matrix(),1e-12));
  auto model=fixture.model;
  model.cut_features.erase(std::remove_if(model.cut_features.begin(),model.cut_features.end(),
      [](const auto& f){return f.name!="right_web";}),model.cut_features.end());
  const auto lines=kerfProjectedLines(model,fixture.ob,corrected,geometry,.001);
  ASSERT_EQ(lines.size(),5u);FeatureCoordinates c(model.cut_features.front());
  EXPECT_TRUE(lines[0].world0.isApprox(nominal*c.start));
  EXPECT_TRUE(lines[1].world0.isApprox(corrected*c.start));
  const auto& attempt=lines.back();EXPECT_EQ(attempt.kind,"attempt");
  EXPECT_TRUE(attempt.world0.isApprox(corrected*(c.start+.2*(c.end-c.start))));
  EXPECT_TRUE(attempt.world1.isApprox(corrected*(c.start+.4*(c.end-c.start))));
  const auto evidence=initializeEvidence(model,{"right_web"},KerfRayConfig{});
  EXPECT_DOUBLE_EQ(evidence.segments.front().interval.s0,0);
  EXPECT_DOUBLE_EQ(evidence.segments.back().interval.s1,1);
  const auto text=kerfProjectionTable(lines,geometry);
  EXPECT_NE(text.find("source_plan=recut"),std::string::npos);
  EXPECT_NE(text.find("s0=0.2 s1=0.4"),std::string::npos);
}

TEST(KerfProjection, LinesUseSameCalibratedPixelTransformAsEvaluator) {
  using namespace hb_robot_skills;
  KerfFixture fixture(0);KerfRayConfig config;
  // Real RGB-D uses a distorted image grid. Force a visible distortion here so
  // reverting either the overlay or evidence path to pinhole projection fails.
  auto info=std::make_shared<sensor_msgs::msg::CameraInfo>(*fixture.ob.rgb_camera_info);
  info->distortion_model="rational_polynomial";
  info->d={.2,-.1,.002,-.003,.03,.01,-.02,.003};
  fixture.ob.rgb_camera_info=info;
  auto model=fixture.model;model.cut_features.erase(std::remove_if(model.cut_features.begin(),model.cut_features.end(),
      [](const auto& f){return f.name!="right_web";}),model.cut_features.end());
  KerfProjectionGeometry g;g.nominal=fixture.world_from_cut;
  const auto lines=kerfProjectedLines(model,fixture.ob,fixture.world_from_cut,g,config.half_kerf_width);
  auto evidence=initializeEvidence(model,{"right_web"},config);std::vector<KerfRayTrace> rays;
  accumulateKerfEvidence(evidence,model,fixture.ob,fixture.world_from_cut,config,{},
      [&](const auto& ray){rays.push_back(ray);});
  ASSERT_FALSE(rays.empty());ASSERT_TRUE(lines[1].visible);
  EXPECT_EQ(std::lround(lines[1].pixel0.x()),rays.front().u);
  EXPECT_EQ(std::lround(lines[1].pixel0.y()),rays.front().v);
  EXPECT_EQ(std::lround(lines[1].pixel1.x()),rays.back().u);
  EXPECT_EQ(std::lround(lines[1].pixel1.y()),rays.back().v);
  // Rendering must clip off-screen lines and never modify the evidence.
  auto large=lines;large[0].pixel0={-1e15,30};large[0].pixel1={1e15,30};
  cv::Mat image=cv::Mat::zeros(60,160,CV_8UC3);drawKerfProjectedLines(image,1,large,g);
  EXPECT_GT(cv::countNonZero(image.reshape(1)),0);
  // Nonfinite geometry is omitted rather than converted to integer pixel coordinates.
  auto invalid=lines;invalid.front().visible=false;
  EXPECT_NO_THROW(drawKerfProjectedLines(image,1,invalid,g));
}

TEST(KerfDiagnostics, MaterialIsRetainedWithoutPretendingItWasResampled) {
  using namespace hb_robot_skills;
  KerfFixture fixture(.303);KerfRayConfig config;config.depth_uncertainty=.0005;
  auto evidence=initializeEvidence(fixture.model,{"right_web"},config);
  accumulateKerfEvidence(evidence,fixture.model,fixture.ob,fixture.world_from_cut,config);
  const auto before=evidence;
  const auto material=std::count_if(before.segments.begin(),before.segments.end(),[](const auto& b){return b.residual_fraction>0;});
  ASSERT_GT(material,0);
  fixture.setDepth(0);std::vector<KerfRayTrace> rays;
  accumulateKerfEvidence(evidence,fixture.model,fixture.ob,fixture.world_from_cut,config,{},
      [&](const auto& r){rays.push_back(r);});
  EXPECT_EQ(evidence.segments,before.segments);
  for(const auto& r:rays) EXPECT_EQ(before.segments.at(r.bin).residual_fraction,0);
  EXPECT_NE(kerfBinTable(evidence,&before).find("retained_material_not_resampled"),std::string::npos);
}

TEST(KerfDiagnostics, DenseInstrumentationPreservesSamplesAndExposesExcludedPixels) {
  using namespace hb_robot_skills;
  KerfFixture fixture(.32);KerfRayConfig config;auto e=initializeEvidence(fixture.model,{"right_web"},config);
  const auto plain=featureDepthProfile(fixture.model,"right_web",fixture.ob,fixture.world_from_cut,config,.015,1,e);
  KerfFrameDiagnostics d;d.limit=100;
  const auto traced=featureDepthProfile(fixture.model,"right_web",fixture.ob,fixture.world_from_cut,config,.015,1,e,
      [&](const auto& r){d.addDense(r);});
  EXPECT_EQ(plain,traced);EXPECT_GT(d.dense_seen,d.dense.size());EXPECT_LE(d.dense.size(),100u);
  EXPECT_GT(d.dense_reasons[static_cast<size_t>(KerfRayReason::OUTSIDE_SLIT)],0u);
}

TEST(KerfDiagnostics, NoReturnProxiesAreExplicitAndNeverAddedToDenseMeasuredCloud) {
  using namespace hb_robot_skills;
  KerfRayTrace r;r.target_valid=true;r.target=Eigen::Vector3d(1,2,3);r.reason=KerfRayReason::INVALID_DEPTH;
  std_msgs::msg::Header h;h.frame_id="world";
  Eigen::Isometry3d tf=Eigen::Isometry3d::Identity();tf.translation().x()=.2;
  auto sparse=kerfDiagnosticCloud({r},tf,h,.002,false,false);
  EXPECT_EQ(sparse.width,1u);
  sensor_msgs::PointCloud2ConstIterator<float> x(sparse,"x"),role(sparse,"role"),valid(sparse,"measured_valid");
  EXPECT_NEAR(*x,1.2,1e-6);EXPECT_EQ(*role,1);EXPECT_EQ(*valid,0);
  EXPECT_EQ(kerfDiagnosticCloud({r},tf,h,.002,false,true).width,0u);
}

TEST(KerfDiagnostics, OpenRulesAreNotAProbabilityOrAnAutomaticSeparationVerdict) {
  using namespace hb_robot_skills;namespace recovery=hb_robot::recovery;
  KerfFixture fixture(.32);KerfRayConfig config;
  auto e=initializeEvidence(fixture.model,{"right_web"},config);
  accumulateKerfEvidence(e,fixture.model,fixture.ob,fixture.world_from_cut,config);
  e.cut_id="test";e.registration_valid=true;
  recovery::State s;s.scene_valid=s.workpiece_pose_valid=s.imu_stable=s.supervision_valid=true;
  auto verdict=recovery::evaluateFeature(e,s,"test","right_web");
  EXPECT_EQ(verdict.status,recovery::State::INCONCLUSIVE);
  EXPECT_NE(verdict.reason.find("no_thickness_flag="),std::string::npos);
  ASSERT_GT(e.open_fraction,0);
  for(const auto& b:e.segments) if(b.open_fraction>0) {EXPECT_EQ(b.confidence,1);EXPECT_FALSE(b.through_thickness_observed);}
  e.pose_version=1;
  EXPECT_EQ(recovery::evaluateFeature(e,s,"test","right_web").reason,"pose_version_mismatch");
}

TEST(KerfDiagnostics, SnapshotNodeWritesTraceAndPublishesDecodablePixelOverlay) {
  using namespace hb_robot_skills;
  if(!rclcpp::ok()) rclcpp::init(0,nullptr);
  const auto directory=std::filesystem::temp_directory_path()/("kerf_diagnostic_test_"+
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  {
    rclcpp::NodeOptions options;options.parameter_overrides({
        rclcpp::Parameter("kerf_diagnostics_verbosity",0),
        rclcpp::Parameter("kerf_diagnostics_directory",directory.string())});
    auto node=std::make_shared<rclcpp::Node>("kerf_diagnostic_snapshot_test",options);
    KerfFixture fixture(.32);KerfRayConfig config;
    auto evidence=initializeEvidence(fixture.model,{"right_web"},config),before=evidence;
    evidence.cut_id="test";KerfFrameDiagnostics data;
    accumulateKerfEvidence(evidence,fixture.model,fixture.ob,fixture.world_from_cut,config,{},
        [&](const auto& r){data.rays.push_back(r);});
    featureDepthProfile(fixture.model,"right_web",fixture.ob,fixture.world_from_cut,config,.015,2,evidence,
        [&](const auto& r){data.addDense(r);});
    KerfDiagnostics diagnostics(*node,"world",config);
    sensor_msgs::msg::CompressedImage::ConstSharedPtr overlay;
    sensor_msgs::msg::CompressedImage::ConstSharedPtr clean_image;
    auto subscription=node->create_subscription<sensor_msgs::msg::CompressedImage>(
        "~/diagnostics/pixel_overlay/compressed",rclcpp::QoS(1).best_effort().transient_local(),
        [&](sensor_msgs::msg::CompressedImage::ConstSharedPtr image) {
          if(image->header.stamp.sec==0 && !image->data.empty()) overlay=image;
        });
    auto clean_subscription=node->create_subscription<sensor_msgs::msg::CompressedImage>(
        "~/diagnostics/rgb/compressed",rclcpp::QoS(1).best_effort().transient_local(),
        [&](sensor_msgs::msg::CompressedImage::ConstSharedPtr image) {
          if(image->header.stamp.sec==0 && !image->data.empty()) clean_image=image;
        });
    diagnostics.begin("test","right_web",1,"local_test");
    diagnostics.frame(fixture.model,fixture.ob,fixture.world_from_cut,evidence,before,data,1,1,true);
    diagnostics.finish(evidence,"test_only");
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while((!overlay || !clean_image) && std::chrono::steady_clock::now()<deadline) {
      rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    EXPECT_TRUE(overlay);
    EXPECT_TRUE(clean_image);
    if(overlay) {
      const auto decoded=cv::imdecode(overlay->data,cv::IMREAD_COLOR);
      EXPECT_FALSE(decoded.empty());EXPECT_LE(decoded.cols,640);
      if(clean_image) {
        const auto clean=cv::imdecode(clean_image->data,cv::IMREAD_COLOR);
        ASSERT_EQ(clean.size(),decoded.size());
        EXPECT_EQ(cv::countNonZero(clean.reshape(1)),0); // Fixture RGB is black; annotations never leak in.
        EXPECT_GT(cv::norm(clean,decoded,cv::NORM_L1),0);
      }
    }
    std::string text;
    for(const auto& entry:std::filesystem::directory_iterator(directory)) {
      std::ifstream file(entry.path());text.append(std::istreambuf_iterator<char>(file),{});
    }
    EXPECT_NE(text.find("PIXEL_ALIAS"),std::string::npos);
    EXPECT_NE(text.find("RAY\t"),std::string::npos);
    EXPECT_NE(text.find("PROJECTION source_plan=unknown"),std::string::npos);
    EXPECT_NE(text.find("EDGE kind=corrected"),std::string::npos);
    EXPECT_NE(text.find("FINAL cut=test"),std::string::npos);
  }
  rclcpp::shutdown();std::filesystem::remove_all(directory);
}

TEST(KerfProjection, ExecutableAxisIntersectionIncludesTiltTranslationAndRecut) {
  using namespace hb_robot_skills;
  KerfFixture fixture(0);auto model=fixture.model;
  model.cut_features.erase(std::remove_if(model.cut_features.begin(),model.cut_features.end(),
      [](const auto& f){return f.name!="right_web";}),model.cut_features.end());
  FeatureCoordinates c(model.cut_features.front());
  Eigen::Isometry3d correction=Eigen::Isometry3d::Identity();
  correction.translation()=Eigen::Vector3d(.012,-.008,.004);
  correction.linear()=Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Isometry3d world=correction*fixture.world_from_cut;
  KerfProjectionGeometry g;g.nominal=fixture.world_from_cut;g.plan="actual_recut";
  KerfAxisPath path;path.plan=g.plan;path.feature="right_web";
  const Eigen::Vector3d n=world.linear()*(-c.inward),t=world.linear()*(c.end-c.start).normalized();
  Eigen::Matrix3d r;r.col(2)=n;r.col(0)=t;r.col(1)=n.cross(t);
  for(double s:{.2,.4}) {
    Eigen::Isometry3d normal=Eigen::Isometry3d::Identity();normal.linear()=r;
    normal.translation()=world*(c.start+s*(c.end-c.start))+.01*n;
    auto pose=motion::axisAwareTcpPose(normal,.01,r*Eigen::AngleAxisd(.47,Eigen::Vector3d::UnitY()).toRotationMatrix());
    ASSERT_TRUE(pose);path.tcp_poses.push_back(*pose);
  }
  g.axis_paths={path};
  const auto lines=kerfProjectedLines(model,fixture.ob,world,g,.001);
  const auto hit=std::find_if(lines.begin(),lines.end(),[](const auto& l){return l.kind=="axis_hit";});
  ASSERT_NE(hit,lines.end());EXPECT_NEAR(hit->s0,.2,1e-10);EXPECT_NEAR(hit->s1,.4,1e-10);
  EXPECT_NEAR((hit->world0-world*(c.start+.2*(c.end-c.start))).norm(),0,1e-10);
  EXPECT_NEAR(hit->clearance0,.01,1e-10);
  const auto tcp=std::find_if(lines.begin(),lines.end(),[](const auto& l){return l.kind=="planned_tcp";});
  ASSERT_NE(tcp,lines.end());EXPECT_GT((tcp->world0-hit->world0).norm(),.01);
  g.axis_paths.front().plan="old_plan";
  const auto mismatched=kerfProjectedLines(model,fixture.ob,world,g,.001);
  EXPECT_EQ(std::count_if(mismatched.begin(),mismatched.end(),[](const auto& l){return l.kind=="axis_hit";}),0);
}
