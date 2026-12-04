#include <gtest/gtest.h>
#include "hb_robot_skills/laser_line_inspection.hpp"

using namespace hb_robot_skills;
namespace {
struct Fixture {
  hb_perception::ProfileModel model;
  hb_perception::ProfileCutFeature feature;
  LaserLineConfig config;
  Eigen::Isometry3d world=Eigen::Isometry3d::Identity();
  Fixture() {
    feature.name="test_flange";feature.type=hb_perception::ProfileCutFeatureType::Flange;
    feature.start={0,0};feature.end={.06f,0};feature.outward_normal={0,1};
    model.cut_features={feature};
  }
  auto geometry() const {return LaserLineGeometry(feature,world);}
  auto bins() const {KerfRayConfig c;c.bin_width=.02;return initializeEvidence(model,{feature.name},c).segments;}
  auto reading() const {
    hb_robot_baumer::msg::BaumerMeasurement r;r.header.frame_id=config.sensor_frame;
    r.measurement_type=6;r.measurement_name="gap_width";r.valid=true;r.quality=0;
    r.value_m=.0016;r.raw_value_mm=1.6;return r;
  }
  auto sample(double s) const {return locateLaserReading(reading(),geometry(),geometry().pose(s,config.standoff),config,bins(),feature.name,.0001);}
};
}

TEST(LaserGeometry, FrontFacingAndLineCrossesKerfUnderWorldRotation) {
  Fixture f;f.world.translation()=Eigen::Vector3d(.1,-.3,.5);
  f.world.linear()=Eigen::AngleAxisd(.6,Eigen::Vector3d(1,2,3).normalized()).toRotationMatrix();
  const auto g=f.geometry();
  for(bool flip:{false,true}) {
    const auto p=g.pose(.3,.18,flip);
    EXPECT_NEAR((p.translation()-(g.start+.3*(g.end-g.start))).dot(g.outward),.18,1e-10);
    EXPECT_NEAR(p.linear().col(2).dot(g.outward),-1,1e-10);
    EXPECT_NEAR(p.linear().col(0).dot(g.tangent),0,1e-10);
    EXPECT_NEAR(p.linear().determinant(),1,1e-10);
    const auto sample=locateLaserReading(f.reading(),g,p,f.config,f.bins(),f.feature.name,.0001);
    EXPECT_TRUE(sample.accepted)<<sample.reason;EXPECT_NEAR(sample.s,.3,1e-10);
  }
}

TEST(LaserGeometry, WebClearanceAppliedOnceBeforeRelocalization) {
  Fixture f;f.feature.type=hb_perception::ProfileCutFeatureType::Web;
  f.world.translation()=Eigen::Vector3d(.02,-.01,.03);
  const auto g=f.geometry();
  EXPECT_NEAR(g.length,.035,1e-8);
  EXPECT_NEAR((g.start-f.world.translation()).x(),.0125,1e-8);
  EXPECT_NEAR((g.end-f.world.translation()).x(),.0475,1e-8);
}

TEST(LaserEvidence, ModeQualityAndMissingDataNeverBecomeZeroOrThroughCut) {
  Fixture f;const auto g=f.geometry();const auto pose=g.pose(.5,.18);
  auto raw=f.reading();auto bins=f.bins();LaserLineBins accumulator(bins,f.feature.name,f.config);
  for(uint8_t quality=1;quality<=4;++quality) {
    raw.quality=quality;
    const auto s=locateLaserReading(raw,g,pose,f.config,bins,f.feature.name,.0001);
    EXPECT_FALSE(s.accepted);EXPECT_TRUE(std::isnan(s.width_m));accumulator.add(s);
  }
  raw=f.reading();raw.measurement_type=7;
  EXPECT_EQ(locateLaserReading(raw,g,pose,f.config,bins,f.feature.name,0).reason,"not_gap_width_mode");
  raw=f.reading();raw.header.frame_id="wrong";
  EXPECT_EQ(locateLaserReading(raw,g,pose,f.config,bins,f.feature.name,0).reason,"sensor_frame_mismatch");
  for(const auto& bin:accumulator.finish()) {
    EXPECT_EQ(bin.observed_fraction,0);EXPECT_TRUE(std::isnan(bin.median_width_m));
    EXPECT_FALSE(bin.through_thickness_observed);
  }
}

TEST(LaserEvidence, OnlyActualPoseAssignsOneDisjointBinAndCell) {
  Fixture f;const auto evidence=f.bins();LaserLineBins bins(evidence,f.feature.name,f.config);
  for(size_t i=0;i<evidence.size();++i) for(size_t j=0;j<f.config.cells;++j) {
    const auto& interval=evidence[i].interval;
    const double s=interval.s0+(j+.5)/f.config.cells*(interval.s1-interval.s0);
    const auto sample=f.sample(s);
    ASSERT_TRUE(sample.accepted)<<sample.reason;
    EXPECT_EQ(sample.bin_index,int(i));EXPECT_EQ(sample.sample_index,int(j));bins.add(sample);
  }
  for(const auto& bin:bins.finish()) {
    EXPECT_EQ(bin.accepted_readings,3u);EXPECT_EQ(bin.covered_cells,3u);EXPECT_EQ(bin.observed_fraction,1);
    EXPECT_NEAR(bin.median_width_m,.0016,1e-10);EXPECT_FALSE(bin.through_thickness_observed);
  }
  const auto boundary=f.sample(evidence[1].interval.s0);
  EXPECT_EQ(boundary.bin_index,1);EXPECT_EQ(boundary.sample_index,0);
  const auto endpoint=f.sample(1.);
  EXPECT_EQ(endpoint.bin_index,int(evidence.size()-1));EXPECT_EQ(endpoint.sample_index,2);
}

TEST(LaserEvidence, PartialCoverageAndMinimumReadingCountRemainVisible) {
  Fixture f;f.config.cells=5;f.config.min_readings=2;
  const auto evidence=f.bins();LaserLineBins bins(evidence,f.feature.name,f.config);
  const auto first=f.sample(evidence[0].interval.s1*.1);
  bins.add(first);
  EXPECT_EQ(bins.finish()[0].covered_cells,0u);
  EXPECT_TRUE(std::isnan(bins.finish()[0].cell_median_width_m[0]));
  bins.add(first);
  EXPECT_EQ(bins.finish()[0].covered_cells,1u);EXPECT_NEAR(bins.finish()[0].observed_fraction,.2,1e-12);
}

TEST(LaserEvidence, BadAlignmentAndUncertainTimingDoNotAcquireGapEvidence) {
  Fixture f;const auto g=f.geometry();const auto raw=f.reading();const auto bins=f.bins();
  const auto classify=[&](const Eigen::Isometry3d& pose,double u=0.){
    return locateLaserReading(raw,g,pose,f.config,bins,f.feature.name,u);
  };
  auto p=g.pose(.5,.18);p.translation()+=g.line_axis*.01;
  EXPECT_EQ(classify(p).reason,"cross_track");
  p=g.pose(.5,.20);EXPECT_EQ(classify(p).reason,"standoff");
  p=g.pose(.5,.18);p.linear()*=Eigen::AngleAxisd(M_PI/2,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  EXPECT_EQ(classify(p).reason,"laser_line_not_across_kerf");
  p=g.pose(.5,.18);p.linear()*=Eigen::AngleAxisd(.3,Eigen::Vector3d::UnitX()).toRotationMatrix();
  EXPECT_EQ(classify(p).reason,"sensor_not_front_facing");
  EXPECT_EQ(classify(g.pose(.5,.18),.002).reason,"timestamp_position_uncertainty");
  EXPECT_EQ(classify(g.pose(-.01,.18)).reason,"outside_feature");
}

TEST(LaserConfig, RejectsInvalidRangesAndZeroSpatialCells) {
  LaserLineConfig c;EXPECT_NO_THROW(c.validate());c.cells=0;EXPECT_THROW(c.validate(),std::invalid_argument);
  c=LaserLineConfig{};c.standoff=.3;EXPECT_THROW(c.validate(),std::invalid_argument);
  c=LaserLineConfig{};c.latency=std::numeric_limits<double>::quiet_NaN();EXPECT_THROW(c.validate(),std::invalid_argument);
}

TEST(LaserReceiver, IsolatedScalarReceptionDoesNotNeedParentExecutorOrValidGap) {
  rclcpp::InitOptions init;init.set_domain_id(218);rclcpp::init(0,nullptr,init);
  {
    auto owner=std::make_shared<rclcpp::Node>("laser_receiver_test");
    LaserLineConfig config;config.topic="/laser_receiver_test/measurement";
    LaserLineReceiver receiver(*owner,config);
    auto publisher=owner->create_publisher<LaserLineReceiver::Message>(config.topic,rclcpp::QoS(10).best_effort());
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while(publisher->get_subscription_count()==0&&std::chrono::steady_clock::now()<until)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_GT(publisher->get_subscription_count(),0u);
    Fixture f;auto message=f.reading();message.valid=false;message.quality=2;
    // A healthy channel with no edge is enough to start an inspection; no edge
    // is data to retain as unknown, not a reason to refuse to search along it.
    receiver.begin();
    for(int i=0;i<20;++i) {
      message.header.stamp=owner->now();message.sequence=i;publisher->publish(message);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(receiver.ready(owner->now()));
    auto batch=receiver.take();EXPECT_GT(batch.first.size(),2u);EXPECT_EQ(batch.second,0u);
    for(const auto& sample:batch.first) EXPECT_EQ(sample.quality,2u);
    message.measurement_type=7;message.measurement_name="gap_center";
    for(int i=0;i<5;++i) {
      message.header.stamp=owner->now();publisher->publish(message);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_FALSE(receiver.ready(owner->now()));
    EXPECT_TRUE(receiver.take().first.empty());
  }
  rclcpp::shutdown();
}
