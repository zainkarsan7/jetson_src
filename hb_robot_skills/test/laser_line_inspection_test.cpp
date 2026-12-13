#include <gtest/gtest.h>
#include "hb_robot_skills/laser_line_inspection.hpp"
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>

using namespace hb_robot_skills;
TEST(LaserIKDiagnostics, ReportsNearBoundaryInsteadOfUnrelatedBranchFlip) {
  LaserIKClosestRejection r;
  r.consider(true,4.64928,4.35675,"elbow","elbow",1.,.15,true);
  r.consider(true,1.00579,.0063,"shoulder_pan","shoulder_pan",1.,.15,true);
  r.consider(true,4.24461,3.95208,"elbow","elbow",1.,.15,true);
  ASSERT_TRUE(r.present);EXPECT_EQ(r.station_joint,"shoulder_pan");
  EXPECT_DOUBLE_EQ(r.station_delta,1.00579);EXPECT_DOUBLE_EQ(r.step_delta,.0063);
  r.consider(false,.1,.001,"wrist","wrist",1.,.15,true);
  EXPECT_TRUE(r.bounds_ok);EXPECT_EQ(r.station_joint,"shoulder_pan");
}
namespace {
struct Fixture {
  hb_perception::ProfileModel model;
  hb_perception::ProfileCutFeature feature;
  LaserLineConfig config;
  Eigen::Isometry3d world=Eigen::Isometry3d::Identity();
  Fixture() {
    config.standoff=.18; // Explicit test geometry, independent of the installed mount default.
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

TEST(LaserGeometry, CadXFacesSurfaceAndZCrossesKerfUnderWorldRotation) {
  Fixture f;f.world.translation()=Eigen::Vector3d(.1,-.3,.5);
  f.world.linear()=Eigen::AngleAxisd(.6,Eigen::Vector3d(1,2,3).normalized()).toRotationMatrix();
  const auto g=f.geometry();
  for(bool flip:{false,true}) {
    const auto p=g.pose(.3,.18,flip);
    EXPECT_NEAR((p.translation()-(g.start+.3*(g.end-g.start))).dot(g.outward),.18,1e-10);
    EXPECT_NEAR(p.linear().col(0).dot(g.outward),-1,1e-10);
    EXPECT_NEAR(p.linear().col(2).dot(g.tangent),0,1e-10);
    EXPECT_NEAR(std::abs(p.linear().col(2).dot(g.line_axis)),1,1e-10);
    EXPECT_NEAR(p.linear().determinant(),1,1e-10);
    const auto sample=locateLaserReading(f.reading(),g,p,f.config,f.bins(),f.feature.name,.0001);
    EXPECT_TRUE(sample.accepted)<<sample.reason;EXPECT_NEAR(sample.s,.3,1e-10);
  }
}

TEST(LaserGeometry, IncidenceTolerancePreservesSurfaceIntersectionAndRoll) {
  Fixture f;const auto g=f.geometry();
  f.config.standoff=.22;f.config.standoff_search_radius=.025;
  for(const auto& choice:laserGeometryChoices(f.config)) for(bool flip:{false,true}) for(double s:{.1,.5,.9}) {
    const auto pose=g.pose(s,choice.standoff,flip,.005,choice.tilt);
    const auto ray=pose.linear().col(0);
    EXPECT_NEAR((pose.translation()-g.start).dot(g.outward),choice.standoff,1e-10);
    EXPECT_NEAR(pose.linear().col(2).dot(g.tangent),0.,1e-10);
    const Eigen::Vector3d hit=pose.translation()+ray*(choice.standoff/(-ray.dot(g.outward)));
    EXPECT_TRUE(hit.isApprox(g.start+s*(g.end-g.start)+.005*g.line_axis,1e-10));
    auto cfg=f.config;cfg.standoff=choice.standoff;
    EXPECT_TRUE(locateLaserReading(f.reading(),g,pose,cfg,f.bins(),f.feature.name,.0001,.005).accepted);
  }
  LaserLineConfig defaults;const auto choices=laserGeometryChoices(defaults);
  ASSERT_EQ(choices.size(),3u);EXPECT_DOUBLE_EQ(choices.front().tilt,0.);
  for(const auto& choice:choices) EXPECT_DOUBLE_EQ(choice.standoff,.22);
}

TEST(LaserIK, EquivalentAnglesPreserveFKWithoutPermittingBranchFlips) {
  const std::string xml=R"(<robot name="angle_test"><link name="base"/><link name="tip"/>
    <joint name="wrist" type="revolute"><parent link="base"/><child link="tip"/>
    <axis xyz="0 0 1"/><limit lower="-6.283185307179586" upper="6.283185307179586" effort="10" velocity="1"/>
    </joint></robot>)";
  auto urdf=urdf::parseURDF(xml);auto srdf=std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf,R"(<robot name="angle_test"><group name="arm"><chain base_link="base" tip_link="tip"/></group></robot>)"));
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
  auto group=model->getJointModelGroup("arm");moveit::core::RobotState seed(model);seed.setToDefaultValues();
  seed.setVariablePosition("wrist",-3.3);seed.update();auto state=seed;
  state.setVariablePosition("wrist",-3.3+2*M_PI);state.update();
  const Eigen::Isometry3d before=state.getGlobalLinkTransform("tip");
  laserNearestEquivalent(state,seed,group);
  EXPECT_NEAR(laserJointDelta(state,seed,group),0.,1e-10);
  EXPECT_TRUE(state.getGlobalLinkTransform("tip").isApprox(before,1e-10));
  state.setVariablePosition("wrist",0.);state.update();laserNearestEquivalent(state,seed,group);
  EXPECT_GT(laserJointDelta(state,seed,group),1.); // Physical branch change remains too far.
  EXPECT_TRUE(state.satisfiesBounds(group));
}

TEST(LaserGeometry, MeasuredSweepHoldsOneRollBranchForFlangeAndWeb) {
  Fixture f;
  f.world.linear()=Eigen::AngleAxisd(-.8,Eigen::Vector3d(3,-1,2).normalized()).toRotationMatrix();
  for(auto type:{hb_perception::ProfileCutFeatureType::Flange,hb_perception::ProfileCutFeatureType::Web}) {
    f.feature.type=type;const auto g=f.geometry();
    const auto first=g.pose(0.,.18),flipped=g.pose(0.,.18,true);
    const Eigen::Matrix3d relative=first.linear().transpose()*flipped.linear();
    EXPECT_TRUE(relative.isApprox(Eigen::AngleAxisd(M_PI,Eigen::Vector3d::UnitX()).toRotationMatrix(),1e-10));
    for(bool flip:{false,true}) for(int i=0;i<=40;++i) {
      const double s=double(i)/40;const auto p=g.pose(s,.18,flip);
      EXPECT_TRUE(p.linear().isApprox(flip?flipped.linear():first.linear(),1e-10));
      EXPECT_NEAR(p.linear().col(2).dot(g.tangent),0.,1e-10);
      // Absolute metres: Eigen's relative isApprox is undefined as a useful
      // tolerance when the expected endpoint is exactly the zero vector.
      EXPECT_LT((p.translation()+.18*p.linear().col(0)-g.start-s*(g.end-g.start)).norm(),1e-10);
    }
  }
}

TEST(LaserEvidence, IndependentlySpecifiedCadPoseMapsForwardXToFeature) {
  Fixture f;const auto g=f.geometry();
  // Identity feature: cut runs along world +X, outward is world +Y.
  // CAD +X looks down -Y, CAD +Z spans the slit along -Z, CAD +Y is -X.
  Eigen::Isometry3d sensor=Eigen::Isometry3d::Identity();
  sensor.linear()<<0.,-1.,0., -1.,0.,0., 0.,0.,-1.;
  sensor.translation()=Eigen::Vector3d(.015,.18,0.);
  const auto sample=locateLaserReading(f.reading(),g,sensor,f.config,f.bins(),f.feature.name,0.);
  ASSERT_TRUE(sample.accepted)<<sample.reason;
  EXPECT_NEAR(sample.s,.25,1e-7);EXPECT_NEAR(sample.standoff_m,.18,1e-10);
  EXPECT_NEAR(sample.surface_point.x,.015,1e-10);EXPECT_NEAR(sample.surface_point.y,0.,1e-10);
  EXPECT_NEAR(sample.surface_point.z,0.,1e-10);
}

TEST(LaserEvidence, RejectsLegacyOpticalAxesAndRollOutsideExistingTolerance) {
  Fixture f;const auto g=f.geometry();const auto bins=f.bins();
  Eigen::Isometry3d legacy=Eigen::Isometry3d::Identity();
  legacy.translation()=g.start+.25*(g.end-g.start)+.18*g.outward;
  legacy.linear().col(0)=g.line_axis;legacy.linear().col(1)=g.tangent;legacy.linear().col(2)=-g.outward;
  EXPECT_EQ(locateLaserReading(f.reading(),g,legacy,f.config,bins,f.feature.name,0.).reason,"sensor_not_front_facing");
  for(bool flip:{false,true}) {
    auto sensor=g.pose(.25,.18,flip);
    sensor.linear()*=Eigen::AngleAxisd(f.config.axis_angle+.01,Eigen::Vector3d::UnitX()).toRotationMatrix();
    EXPECT_NEAR(sensor.linear().col(0).dot(g.outward),-1.,1e-10);
    EXPECT_EQ(locateLaserReading(f.reading(),g,sensor,f.config,bins,f.feature.name,0.).reason,"laser_line_not_across_kerf");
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
  EXPECT_DOUBLE_EQ(bins.finish()[0].cell_median_width_m[0],first.width_m); // Raw width retained before qualification.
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
  p=g.pose(.5,.18);p.linear()*=Eigen::AngleAxisd(M_PI/2,Eigen::Vector3d::UnitX()).toRotationMatrix();
  EXPECT_EQ(classify(p).reason,"laser_line_not_across_kerf");
  p=g.pose(.5,.18);p.linear()*=Eigen::AngleAxisd(.3,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  EXPECT_EQ(classify(p).reason,"sensor_not_front_facing");
  EXPECT_EQ(classify(g.pose(.5,.18),.002).reason,"timestamp_position_uncertainty");
  EXPECT_EQ(classify(g.pose(-.01,.18)).reason,"outside_feature");
}

TEST(LaserConfig, RejectsInvalidRangesAndZeroSpatialCells) {
  LaserLineConfig c;EXPECT_NO_THROW(c.validate());c.cells=0;EXPECT_THROW(c.validate(),std::invalid_argument);
  c=LaserLineConfig{};c.standoff=.3;EXPECT_THROW(c.validate(),std::invalid_argument);
  c=LaserLineConfig{};c.latency=std::numeric_limits<double>::quiet_NaN();EXPECT_THROW(c.validate(),std::invalid_argument);
}

TEST(LaserGeometry, ParallelOffsetsPreserveRollStandoffAndWholeFeature) {
  Fixture f;f.world.linear()=Eigen::AngleAxisd(.4,Eigen::Vector3d(1,3,2).normalized()).toRotationMatrix();
  const auto g=f.geometry();
  const auto offsets=laserSweepOffsets(.01);
  ASSERT_EQ(offsets.size(),5u);EXPECT_DOUBLE_EQ(offsets.front(),0.);
  for(double offset:offsets) for(bool flip:{false,true}) {
    const auto start=g.pose(0.,f.config.standoff,flip,offset);
    const auto end=g.pose(1.,f.config.standoff,flip,offset);
    EXPECT_TRUE((end.translation()-start.translation()).isApprox(g.end-g.start,1e-12));
    for(double s:{0.,.25,.5,.75,1.}) {
      const auto p=g.pose(s,f.config.standoff,flip,offset);
      EXPECT_TRUE(p.linear().isApprox(start.linear(),1e-12));
      EXPECT_NEAR((p.translation()-g.start).dot(g.outward),f.config.standoff,1e-12);
      EXPECT_NEAR((p.translation()-g.start).dot(g.line_axis),offset,1e-12);
      EXPECT_NEAR(p.linear().col(0).dot(g.outward),-1.,1e-12);
      EXPECT_NEAR(p.linear().col(2).dot(g.tangent),0.,1e-12);
    }
  }
  EXPECT_EQ(laserSweepOffsets(0.).size(),1u);
  EXPECT_THROW(laserSweepOffsets(.03),std::invalid_argument);
}

TEST(LaserEvidence, ApprovedParallelOffsetUsesActualPoseAndRetainsTrackingGate) {
  Fixture f;const auto g=f.geometry();const auto bins=f.bins();
  for(double offset:{-.01,.01}) {
    auto p=g.pose(.25,f.config.standoff,false,offset);
    auto sample=locateLaserReading(f.reading(),g,p,f.config,bins,f.feature.name,.0001,offset);
    ASSERT_TRUE(sample.accepted)<<sample.reason;
    EXPECT_NEAR(sample.s,.25,1e-8);EXPECT_NEAR(sample.cross_track_m,offset,1e-10);
    EXPECT_EQ(sample.bin_index,0);EXPECT_EQ(sample.sample_index,2);
    // Same pose without a matching approved offset is still rejected.
    EXPECT_EQ(locateLaserReading(f.reading(),g,p,f.config,bins,f.feature.name,.0001).reason,"cross_track");
    p.translation()+=g.line_axis*(f.config.cross_track+.001);
    EXPECT_EQ(locateLaserReading(f.reading(),g,p,f.config,bins,f.feature.name,.0001,offset).reason,"cross_track");
  }
  EXPECT_EQ(locateLaserReading(f.reading(),g,g.pose(.5,.18),f.config,bins,f.feature.name,0.,.021).reason,
      "invalid_planned_cross_track");
}

TEST(LaserDiagnostics, FailurePoseBranchAndWaypointSurviveInLatchedMarkers) {
  LaserSweepDiagnostic d;d.candidate=7;d.feature="web";d.seed="cut_retract_hint";
  d.flip=true;d.offset=-.01;d.waypoint=3;d.steps=30;d.s=.1;
  d.stage="waypoint_validation";d.predicate="station_joint_delta";d.station_joint="wrist_3";
  d.has_actual=true;d.station_delta=1.2;
  d.target.translation()=Eigen::Vector3d(.1,.2,.3);d.targets={d.target};
  const auto text=laserSweepDiagnosticText(d);
  EXPECT_NE(text.find("roll_deg=180"),std::string::npos);
  EXPECT_NE(text.find("waypoint=3/30"),std::string::npos);
  EXPECT_NE(text.find("station_joint=wrist_3"),std::string::npos);
  const auto markers=laserSweepMarkers({d},"world",builtin_interfaces::msg::Time{});
  ASSERT_FALSE(markers.markers.empty());
  EXPECT_EQ(markers.markers.front().action,visualization_msgs::msg::Marker::DELETEALL);
  bool failed=false,label=false;
  for(const auto& m:markers.markers) {
    if(m.ns=="laser/web/failed_waypoint") {
      failed=true;EXPECT_DOUBLE_EQ(m.pose.position.x,.1);EXPECT_DOUBLE_EQ(m.pose.position.z,.3);
      EXPECT_EQ(m.header.frame_id,"world");EXPECT_EQ(m.id,7);
    }
    if(m.ns=="laser/web/status") {label=true;EXPECT_NE(m.text.find("cut_retract_hint"),std::string::npos);}
  }
  EXPECT_TRUE(failed);EXPECT_TRUE(label);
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

TEST(LaserEvidence, NoEdgeIsNegativeEvidenceButNeverAZeroWidth) {
  Fixture f;auto raw=f.reading();raw.valid=false;raw.quality=2;
  auto bins=f.bins();LaserLineBins accumulator(bins,f.feature.name,f.config);
  const auto sample=locateLaserReading(raw,f.geometry(),f.geometry().pose(.5,.18),f.config,bins,f.feature.name,0);
  EXPECT_TRUE(sample.no_edge);EXPECT_FALSE(sample.accepted);EXPECT_TRUE(std::isnan(sample.width_m));
  accumulator.add(sample);const auto out=accumulator.finish();
  EXPECT_EQ(out.at(sample.bin_index).assessed_cells,1u);
  EXPECT_EQ(out.at(sample.bin_index).cell_no_edge_readings.at(sample.sample_index),1u);
  EXPECT_TRUE(std::isnan(out.at(sample.bin_index).median_width_m));
  raw.quality=3;
  EXPECT_FALSE(locateLaserReading(raw,f.geometry(),f.geometry().pose(.5,.18),f.config,bins,f.feature.name,0).no_edge);
}

TEST(LaserEvidence, MultiplePassesRetainSubthresholdCountsAndExactWidths) {
  LaserLineConfig config;config.cells=1;config.min_readings=3;
  hb_robot_interfaces::msg::KerfSegmentEvidence evidence;
  evidence.interval.segment_id="web";evidence.interval.s0=0;evidence.interval.s1=1;
  LaserLineBins accumulated({evidence},"web",config);
  hb_robot_interfaces::msg::KerfLaserSample sample;
  sample.bin_index=sample.sample_index=0;sample.accepted=true;sample.width_m=.002;
  accumulated.add(sample);sample.width_m=.004;accumulated.add(sample);
  sample.accepted=false;sample.no_edge=true;accumulated.add(sample);
  const auto first=accumulated.finish().front();
  EXPECT_EQ(first.cell_valid_readings.front(),2u);EXPECT_EQ(first.cell_no_edge_readings.front(),1u);
  EXPECT_EQ(first.assessed_cells,0u);EXPECT_DOUBLE_EQ(first.cell_median_width_m.front(),.003);
  sample.accepted=true;sample.no_edge=false;sample.width_m=.008;accumulated.add(sample);
  const auto second=accumulated.finish().front();
  EXPECT_EQ(second.cell_valid_readings.front(),3u);EXPECT_EQ(second.cell_no_edge_readings.front(),1u);
  EXPECT_EQ(second.covered_cells,1u);EXPECT_DOUBLE_EQ(second.cell_median_width_m.front(),.004);
  EXPECT_EQ(accumulated.finish().front().cell_valid_readings.front(),3u); // Publishing is not another vote.
}
