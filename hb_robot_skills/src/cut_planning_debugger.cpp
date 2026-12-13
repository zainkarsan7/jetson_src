// Offline production-planner harness. No execution methods or hardware clients.
#include "hb_robot_skills/planning_debug_fixture.hpp"
#include "hb_robot_skills/cut_relocalizer.hpp"
#include "hb_robot_skills/cut_transit_parameters.hpp"
#include "hb_robot_skills/planning_pipeline_parameters.hpp"
#include "hb_robot_skills/motion/cut_graph_planner.hpp"
#include "hb_robot_skills/motion/flange_tail.hpp"
#include "hb_robot_skills/motion/checked_joint_path.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"
#include "hb_robot_perception/profile_mesh_builder.hpp"
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <atomic>
#include <thread>
#include <iomanip>

namespace hb_robot_skills {
namespace fs=std::filesystem;
using Group=moveit::planning_interface::MoveGroupInterface;
using Plan=Group::Plan;
using State=moveit::core::RobotState;
using Marker=visualization_msgs::msg::Marker;
using Markers=visualization_msgs::msg::MarkerArray;
using namespace debug_fixture;

class PlanningDebugger {
public:
  explicit PlanningDebugger(rclcpp::Node::SharedPtr node):node_(std::move(node)),private_(node_) {
    // A separate domain prevents accidental interaction with production latched
    // topics, including absolute topic names in reused helpers.
    const char* domain=std::getenv("ROS_DOMAIN_ID");
    if(!domain || std::string(domain)!="217") throw std::runtime_error("Debugger requires ROS_DOMAIN_ID=217 (isolated from production)");
    fixture_=parameter<std::string>("fixture_dir","");
    if(fixture_.empty() || !fs::exists(fixture_/"manifest.json")) throw std::runtime_error("fixture_dir must contain manifest.json");
    group_name_=parameter<std::string>("planning_group","manipulator");
    tcp_=parameter<std::string>("plasma_link","ur10e_torch_link");
    camera_=parameter<std::string>("relocalization.camera_link","camera_visor");
    const auto qos=rclcpp::QoS(1).reliable().transient_local();
    scene_pub_=node_->create_publisher<moveit_msgs::msg::PlanningScene>("~/scene",qos);
    state_pub_=node_->create_publisher<moveit_msgs::msg::DisplayRobotState>("~/candidate_robot",qos);
    markers_pub_=node_->create_publisher<Markers>("~/graph",qos);
    laser_pub_=node_->create_publisher<Markers>("~/laser_candidates",qos);
    status_pub_=node_->create_publisher<std_msgs::msg::String>("~/status",qos);
    preview_pub_=node_->create_publisher<moveit_msgs::msg::DisplayTrajectory>("~/preview",qos);
    description_pub_=node_->create_publisher<std_msgs::msg::String>("/robot_description",qos);
    std_msgs::msg::String description;description.data=node_->get_parameter("robot_description").as_string();description_pub_->publish(description);
    auto tf=std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    // Only request construction uses MGI. Namespaced action clients never send
    // a goal; a 1 ms discovery wait allows startup with NO MoveGroup server.
    Group::Options options(group_name_,"robot_description","/planning_debug/no_execution");
    group_=std::make_unique<Group>(node_,options,tf,rclcpp::Duration::from_seconds(.001));
    group_->setEndEffectorLink(tcp_);
    model_=group_->getRobotModel();frame_=model_->getModelFrame();
    scene_=std::make_shared<planning_scene::PlanningScene>(model_);
    estimate_=read<hb_robot_interfaces::msg::ProfileEstimate>(fixture_/"estimate.cdr");
    if(estimate_.header.frame_id!=frame_) throw std::runtime_error("Estimate frame differs from robot model frame; transform the fixture explicitly");
    auto geometry=hb_perception::ProfileLibrary::find(estimate_.profile_name);
    if(!geometry) throw std::runtime_error("Profile not in installed library: "+estimate_.profile_name);
    geometry_=*geometry;
    const bool has_scene=fs::exists(fixture_/"scene.cdr");
    if(has_scene) {
      const auto msg=read<moveit_msgs::msg::PlanningScene>(fixture_/"scene.cdr");
      if(msg.is_diff || msg.robot_state.joint_state.name.empty()) throw std::runtime_error("Fixture requires full PlanningScene, not a diff or missing state");
      if(!scene_->setPlanningSceneMsg(msg)) throw std::runtime_error("PlanningScene import failed");
    }
    if(!scene_->getWorld()->hasObject("wk_workpiece_collision")) {
      if(!parameter<bool>("allow_generated_workpiece",false)) throw std::runtime_error("No workpiece collision geometry: explicit allow_generated_workpiece required");
      const double half=parameter<double>("generated_workpiece_half_length_m",.5);
      if(!std::isfinite(half)||half<=0) throw std::runtime_error("Invalid generated extrusion length");
      auto mesh=hb_perception::ProfileMeshBuilder().extrude(geometry_,-half,half);
      if(!mesh) throw std::runtime_error("Could not extrude profile");
      moveit_msgs::msg::CollisionObject object;object.header=estimate_.header;object.id="wk_workpiece_collision";
      object.pose.orientation.w=1.;object.meshes.push_back(*mesh);object.mesh_poses.push_back(estimate_.pose);
      object.operation=object.ADD;scene_->processCollisionObjectMsg(object);
      scope_=has_scene?"captured_environment_historical_generated_workpiece":"workpiece_only_NO_ENVIRONMENT";
    } else scope_=parameter<std::string>("fixture_scope","saved_scene");
    // Same normalization as production local-cut planning; preserves ACM,
    // padding, attachments and every environment obstacle.
    scene_=localCutScene(scene_,CutLocalContext{});
    auto info=read<sensor_msgs::msg::CameraInfo>(fixture_/"camera_info.cdr");
    auto extrinsic=read<geometry_msgs::msg::TransformStamped>(fixture_/"camera_extrinsic.cdr");
    if(extrinsic.header.frame_id!=camera_ || extrinsic.child_frame_id!=info.header.frame_id)
      throw std::runtime_error("Camera extrinsic frame mismatch");
    CutRelocalizer::PlanningInputs inputs;inputs.camera_info=info;
    inputs.link_from_optical=tf2::transformToEigen(extrinsic);
    velocity_=parameter<double>("transit.velocity_scaling",.05);
    acceleration_=parameter<double>("transit.acceleration_scaling",.01);
    relocalizer_=std::make_unique<CutRelocalizer>(node_,*group_,velocity_,acceleration_,inputs);
    for(const auto* id:{"ompl","pilz_industrial_motion_planner"}) declarePlanningPipeline(*node_,id);
    static_tf_=std::make_unique<tf2_ros::StaticTransformBroadcaster>(node_);
    // RViz needs only the fixed root frame; robot states/trajectories carry joints.
    geometry_msgs::msg::TransformStamped root;root.header.frame_id="planning_debug_world";root.child_frame_id=frame_;
    root.header.stamp=node_->now();root.transform.rotation.w=1.;static_tf_->sendTransform(root);
    scene_->getPlanningSceneMsg(scene_message_);scene_pub_->publish(scene_message_);
    relocalizer_->setPlanningObservers(
      [this](const State& state,const std::string& origin,const std::string& predicate) {
        check();event("station",active_feature_,origin+": "+predicate+collisionDetail(state));
        poseMarker(state.getGlobalLinkTransform(camera_),"station/"+active_feature_,predicate=="accepted"?2:predicate=="checking_connectors"?1:0,origin+" "+predicate);
        publishState(state);publishMarkers();
      },[this](const LaserSweepDiagnostic& d) {
        check();event("laser",d.feature,laserSweepDiagnosticText(d));
        // A candidate emits pending and final events. Marker arrays require
        // unique namespace/id pairs: retain its newest state, not both events.
        const auto existing=std::find_if(laser_attempts_.begin(),laser_attempts_.end(),[&](const auto& previous){return previous.feature==d.feature && previous.candidate==d.candidate;});
        if(existing!=laser_attempts_.end()) *existing=d;
        else {
          if(laser_attempts_.size()>=80) laser_attempts_.erase(laser_attempts_.begin());
          laser_attempts_.push_back(d);
        }
        const auto now=std::chrono::steady_clock::now();
        if(d.predicate=="accepted" || now-last_laser_>=std::chrono::milliseconds(250)) {
          laser_pub_->publish(laserSweepMarkers(laser_attempts_,frame_,node_->now()));last_laser_=now;
        }
      },[this](const auto& route) {
        write(run_dir_/(active_feature_+"_laser_route.cdr"),route);
        for(size_t i=0;i<route.legs.size();++i) {
          Plan p;p.start_state_=route.starts.at(i);p.trajectory_=route.legs[i];
          savePlan(active_feature_,"laser_"+std::to_string(i),p,scene_);
        }
      });
    plan_service_=node_->create_service<std_srvs::srv::Trigger>("~/plan",[this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      response->success=start();response->message=response->success?"Planning started; watch ~/status and ~/graph":"Already planning";
    });
    cancel_service_=node_->create_service<std_srvs::srv::Trigger>("~/cancel",[this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      canceled_=true;response->success=true;response->message="Cancellation requested; bounded planner calls finish before exit";
    });
    // The MoveIt RViz scene display asks once at startup. Serve the immutable
    // snapshot inside domain 217; no connection to the production scene monitor.
    scene_service_=node_->create_service<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene",[this](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response> response){response->scene=scene_message_;});
    // Some MoveIt RViz displays use volatile subscriptions. Send retained data
    // once when a new display connects; no live-system polling or periodic scene stream.
    discovery_timer_=node_->create_wall_timer(std::chrono::seconds(1),[this] {
      std::lock_guard<std::mutex> lock(publications_mutex_);
      const auto scene_count=scene_pub_->get_subscription_count();
      if(scene_count>scene_subscribers_)scene_pub_->publish(scene_message_);
      scene_subscribers_=scene_count;
      const auto preview_count=preview_pub_->get_subscription_count();
      if(preview_count>preview_subscribers_ && !latest_preview_.trajectory.empty())preview_pub_->publish(latest_preview_);
      preview_subscribers_=preview_count;
      for(const auto& entry:trajectory_pubs_) {
        const auto count=entry.second->get_subscription_count();
        if(count>trajectory_subscribers_[entry.first])entry.second->publish(trajectory_messages_.at(entry.first));
        trajectory_subscribers_[entry.first]=count;
      }
    });
    status("READY scope="+scope_+" no_execution=1 no_supervision=1");
  }
  ~PlanningDebugger(){canceled_=true;if(worker_.joinable())worker_.join();}
  bool start() {
    if(busy_.exchange(true))return false;
    if(worker_.joinable()) worker_.join();
    canceled_=false;finished_=false;
    worker_=std::thread([this]{
      try {run();} catch(const std::exception& e) {succeeded_=false;status(std::string("FAILED debugger: ")+e.what());}
      busy_=false;finished_=true;});return true;
  }
  bool finished()const{return finished_;}
  bool succeeded()const{return succeeded_;}
private:
  template<class T>T parameter(const std::string& name,T value) {
    if(!node_->has_parameter(name))node_->declare_parameter<T>(name,value);
    return node_->get_parameter(name).get_value<T>();
  }
  void check(){if(canceled_||!rclcpp::ok())throw std::runtime_error("debug planning canceled");motion::PlanningBudgetScope::check("debugger");}
  void status(const std::string& text) {std_msgs::msg::String m;m.data=text;status_pub_->publish(m);RCLCPP_INFO(node_->get_logger(),"[PLANNING DEBUG] %s",text.c_str());}
  void event(const std::string& stage,const std::string& feature,const std::string& detail) {
    events_<<"{\"stage\":"<<quoted(stage)<<",\"feature\":"<<quoted(feature)<<",\"detail\":"<<quoted(detail)<<"}\n";events_.flush();
  }
  geometry_msgs::msg::Point point(const Eigen::Vector3d& p) {geometry_msgs::msg::Point m;m.x=p.x();m.y=p.y();m.z=p.z();return m;}
  Marker marker(const std::string& ns,int type,int color) {
    Marker m;m.header.frame_id=frame_;m.header.stamp=node_->now();m.ns=ns;m.id=marker_id_++;m.type=type;m.action=Marker::ADD;
    m.pose.orientation.w=1.;m.color.a=.8;m.color.r=color==0?1:.15;m.color.g=color==2?1:color==1?.65:.15;m.color.b=color==3?1:.1;return m;
  }
  void poseMarker(const Eigen::Isometry3d& pose,const std::string& ns,int color,const std::string& text="",bool retained=false) {
    auto& output=retained?selected_markers_:markers_;
    auto m=marker(ns,Marker::ARROW,color);m.scale.x=.004;m.scale.y=.009;m.scale.z=.012;
    m.points={point(pose.translation()),point(pose.translation()+.04*pose.linear().col(2))};output.markers.push_back(m);
    if(!text.empty()) {auto t=marker(ns+"/labels",Marker::TEXT_VIEW_FACING,color);t.scale.z=.009;t.pose.position=point(pose.translation()+Eigen::Vector3d(0,0,.015));t.text=text;output.markers.push_back(t);}
  }
  void publishMarkers(bool force=false) {
    const auto now=std::chrono::steady_clock::now();
    if(!force && now-last_markers_<std::chrono::milliseconds(250))return;
    last_markers_=now;
    // Display bounded recent candidate history; disk events retain all decisions.
    if(markers_.markers.size()>800) markers_.markers.erase(markers_.markers.begin(),markers_.markers.begin()+200);
    auto out=markers_;out.markers.insert(out.markers.end(),selected_markers_.markers.begin(),selected_markers_.markers.end());Marker clear;clear.action=Marker::DELETEALL;out.markers.insert(out.markers.begin(),clear);markers_pub_->publish(out);
  }
  std::string collisionDetail(const State& state) {
    collision_detection::CollisionRequest req;req.group_name=group_name_;req.contacts=true;req.max_contacts=4;
    collision_detection::CollisionResult result;scene_->checkCollision(req,result,state);
    std::ostringstream text;
    for(const auto& entry:result.contacts) {
      text<<" pair="<<entry.first.first<<"/"<<entry.first.second;
      if(!entry.second.empty()) text<<" depth_mm="<<1000*entry.second.front().depth;
    }
    return text.str();
  }
  void publishState(const State& state) {moveit_msgs::msg::DisplayRobotState m;moveit::core::robotStateToRobotStateMsg(state,m.state);state_pub_->publish(m);}
  State endpoint(const Plan& p,bool first=false) {
    State state(scene_->getCurrentState());moveit::core::robotStateMsgToRobotState(p.start_state_,state);
    const auto& jt=p.trajectory_.joint_trajectory;if(jt.points.empty())throw std::runtime_error("empty trajectory");
    state.setVariablePositions(jt.joint_names,(first?jt.points.front():jt.points.back()).positions);state.update();return state;
  }
  void pathMarker(const Plan& p,const std::string& name,int color) {
    auto m=marker(name,Marker::LINE_STRIP,color);m.scale.x=.003;State s(scene_->getCurrentState());
    moveit::core::robotStateMsgToRobotState(p.start_state_,s);
    for(const auto& q:p.trajectory_.joint_trajectory.points) {s.setVariablePositions(p.trajectory_.joint_trajectory.joint_names,q.positions);s.update();m.points.push_back(point(s.getGlobalLinkTransform(tcp_).translation()));}
    if(color==2)selected_markers_.markers.push_back(m);else markers_.markers.push_back(m);
  }
  void savePlan(const std::string& feature,const std::string& phase,const Plan& p,const planning_scene::PlanningSceneConstPtr& validation_scene) {
    std::string reason;if(!motion::checkedJointPath(p.trajectory_,validation_scene,group_name_,reason))throw std::runtime_error(phase+": "+reason);
    const std::string name=feature+"/"+phase;
    moveit_msgs::msg::DisplayTrajectory msg;msg.model_id=model_->getName();msg.trajectory_start=p.start_state_;msg.trajectory.push_back(p.trajectory_);
    {
      std::lock_guard<std::mutex> lock(publications_mutex_);
      auto& publisher=trajectory_pubs_[name];if(!publisher)publisher=node_->create_publisher<moveit_msgs::msg::DisplayTrajectory>("~/trajectories/run_"+run_dir_.filename().string()+"/"+name,rclcpp::QoS(1).reliable().transient_local());
      trajectory_messages_[name]=msg;latest_preview_=msg;publisher->publish(msg);preview_pub_->publish(msg);
    }
    write(run_dir_/(feature+"_"+phase+".cdr"),msg);pathMarker(p,name,2);publishMarkers();
    double travel=0.,peak_z=-std::numeric_limits<double>::infinity();
    const auto& jt=p.trajectory_.joint_trajectory;auto state=endpoint(p,true);
    for(size_t i=0;i<jt.points.size();++i) {
      state.setVariablePositions(jt.joint_names,jt.points[i].positions);state.update();peak_z=std::max(peak_z,state.getGlobalLinkTransform(tcp_).translation().z());
      if(i)for(size_t j=0;j<jt.joint_names.size();++j)travel+=std::abs(jt.points[i].positions[j]-jt.points[i-1].positions[j]);
    }
    poseMarker(endpoint(p,true).getGlobalLinkTransform(tcp_),name+"/start",2,phase,true);
    event("route",feature,phase+" valid points="+std::to_string(jt.points.size())+" joint_travel_rad="+std::to_string(travel)+" peak_tcp_z_m="+std::to_string(peak_z));
  }
  std::optional<Plan> linear(const State& from,const State& to,double speed) {
    check();group_->clearPoseTargets();group_->clearPathConstraints();group_->setStartState(from);group_->setJointValueTarget(to);
    group_->setPlanningPipelineId("pilz_industrial_motion_planner");group_->setPlannerId("LIN");
    group_->setMaxVelocityScalingFactor(speed);group_->setMaxAccelerationScalingFactor(.1);
    group_->setPlanningTime(motion::PlanningBudgetScope::slice(5.,"linear"));Plan p;
    const auto code=private_.plan(*group_,p,scene_);check();
    if(code!=moveit::core::MoveItErrorCode::SUCCESS){event("process_reject",active_feature_,"LIN code="+std::to_string(code.val));return {};}
    std::string reason;if(!motion::checkedJointPath(p.trajectory_,scene_,group_name_,reason)){event("process_reject",active_feature_,reason);return {};}
    pathMarker(p,"process_candidates/"+active_feature_,1);publishMarkers();return p;
  }
  std::optional<Plan> transit(const State& from,const State& to,const State& home) {
    check();auto options=cutTransitSearchParameters(*node_);options.scene=scene_;options.guide_link=tcp_;
    options.velocity_scaling=velocity_;options.acceleration_scaling=acceleration_;
    options.guided_joint_limits_rad.assign(from.getJointModelGroup(group_name_)->getVariableCount(),1.25);
    home.copyJointGroupPositions(group_name_,options.home_joints);options.guided_check_step_rad=.01;
    options.request_plan_in_scene=[&](auto& group,auto& plan,const auto& transit_scene) {
      check();auto result=private_.plan(group,plan,transit_scene);check();
      event("transit_attempt",active_feature_,group.getPlanningPipelineId()+"/"+group.getPlannerId()+" code="+std::to_string(result.val));
      if(result==moveit::core::MoveItErrorCode::SUCCESS){pathMarker(plan,"transit_candidates/"+active_feature_,1);publishMarkers();}return result;
    };
    motion::PlanningBudget budget(parameter<double>("transit_planning_timeout_s",30.),[this]{return canceled_.load();});motion::PlanningBudgetScope scope(budget);
    return motion::planTransit(*group_,node_->get_logger(),from,to,options);
  }
  void run() {
    succeeded_=false;finished_=false;markers_.markers.clear();selected_markers_.markers.clear();laser_attempts_.clear();
    const auto serial=std::chrono::system_clock::now().time_since_epoch().count();
    run_dir_=fs::path(parameter<std::string>("output_dir",(fixture_/"results").string()))/std::to_string(serial);
    {
      std::lock_guard<std::mutex> lock(publications_mutex_);
      trajectory_pubs_.clear();trajectory_messages_.clear();trajectory_subscribers_.clear();
      latest_preview_={};latest_preview_.model_id=model_->getName();
      const auto& snapshot=scene_->getCurrentState();moveit::core::robotStateToRobotStateMsg(snapshot,latest_preview_.trajectory_start);
      moveit_msgs::msg::RobotTrajectory hold;hold.joint_trajectory.joint_names=snapshot.getJointModelGroup(group_name_)->getVariableNames();
      trajectory_msgs::msg::JointTrajectoryPoint p;snapshot.copyJointGroupPositions(group_name_,p.positions);hold.joint_trajectory.points.push_back(p);
      latest_preview_.trajectory.push_back(hold);preview_pub_->publish(latest_preview_);
    }
    publishMarkers(true);
    fs::create_directories(run_dir_);fs::copy_file(fixture_/"manifest.json",run_dir_/"fixture_manifest.json");events_.open(run_dir_/"events.jsonl");
    size_t solved=0,total=0;std::string error;
    const auto wanted=parameter<std::vector<std::string>>("features",{});
    if(!wanted.empty()) total=wanted.size();
    else {
      bool has_web=false;
      for(const auto& f:geometry_.cut_features) {
        if(f.type==hb_perception::ProfileCutFeatureType::Flange) ++total;
        if(f.type==hb_perception::ProfileCutFeatureType::Web) has_web=true;
      }
      if(has_web) ++total;
    }
    try {
      motion::PlanningBudget budget(parameter<double>("planning_budget_s",600.),[this]{return canceled_.load();});motion::PlanningBudgetScope scope(budget);
      status("RUNNING scope="+scope_+" output="+run_dir_.string());
      moveit_msgs::msg::PlanningScene fixture_scene;scene_->getPlanningSceneMsg(fixture_scene);write(run_dir_/"scene.cdr",fixture_scene);
      write(run_dir_/"estimate.cdr",estimate_);
      std::ofstream params(run_dir_/"parameters.txt");
      for(const auto& n:node_->list_parameters({},20).names) {
        // MoveIt declares optional compatibility aliases without defaults.
        // An unset alias is diagnostic data, not a planning failure.
        try {params<<n<<" = "<<node_->get_parameter(n).value_to_string()<<'\n';}
        catch(const rclcpp::exceptions::ParameterUninitializedException&) {params<<"<unset>\n";}
      }
      State home(scene_->getCurrentState());const auto* jmg=model_->getJointModelGroup(group_name_);
      const auto home_name=parameter<std::string>("inspection_home_state","inspection_haulotte");
      if(!home.setToDefaultValues(jmg,home_name))throw std::runtime_error("Unknown home: "+home_name);
      home.update();
      std::string why;if(!motion::checkedStationaryState(home,scene_,group_name_,why)){publishState(home);throw std::runtime_error("Home rejected: "+why);}
      motion::CutPlannerOptions go;
      go.max_pose_samples=parameter<int>("cut_geometry.max_pose_samples",48);go.feasible_samples=parameter<int>("cut_geometry.feasible_samples",4);
      go.refinement_iterations=parameter<int>("cut_geometry.refinement_iterations",8);go.ik_timeout_s=parameter<double>("cut_geometry.ik_timeout_s",.05);
      go.waypoint_beam_width=parameter<int>("cut_geometry.waypoint_beam_width",3);go.explore_ik_branches=parameter<bool>("cut_geometry.explore_ik_branches",true);
      go.ik_consistency_rad=parameter<double>("cut_geometry.ik_consistency_rad",2.);go.repair_joint_step_rad=parameter<double>("cut_geometry.repair_joint_step_rad",.03);
      go.repair_roll_step_rad=parameter<double>("cut_geometry.repair_roll_step_rad",.15);
      go.direction_seed_states=parameter<std::vector<std::string>>("cut_geometry.direction_seed_states",{"cut_forward","cut_down","cut_up"});
      go.direction_seed_pose_samples=parameter<int>("cut_geometry.direction_seed_pose_samples",12);
      motion::CutPlanner planner(model_,group_name_,tcp_,go);
      planner.setDebugVisCallback([&](const auto& segment){check();active_feature_=segment.name;for(const auto* pose:{&segment.approach_pose,&segment.start_pose,&segment.end_pose,&segment.retract_pose})poseMarker(*pose,"cut_poses/"+segment.name,1);publishMarkers();});
      planner.setCollisionDebugVisCallback([&](const auto& e){check();std::ostringstream detail;detail<<e.label<<"/"<<e.strategy<<" sample="<<e.sample<<" iter="<<e.iter;
        for(const auto& c:e.contacts)detail<<" contact="<<c.robot_link<<"/wk_workpiece_collision depth_mm="<<c.depth*1000;
        event("cut_ik",active_feature_,detail.str()+collisionDetail(e.state));poseMarker(e.nominal_tcp_pose,"cut_ik",e.strategy=="accepted"?2:0);publishState(e.state);publishMarkers();});
      motion::CutRequest request;request.standoff=parameter<double>("standoff",.01);request.approach_dist=parameter<double>("approach_dist",.05);
      request.retract_dist=parameter<double>("retract_dist",.05);request.torch_diameter=parameter<double>("torch_diameter",.025);
      request.pos_tol=parameter<double>("pos_tol",.003);request.ang_tol=parameter<double>("ang_tol",.15);
      const auto selected=parameter<std::vector<std::string>>("features",{});
      auto requested_geometry=geometry_;
      if(!selected.empty()) requested_geometry.cut_features.erase(std::remove_if(requested_geometry.cut_features.begin(),requested_geometry.cut_features.end(),[&](const auto& f){return std::find(selected.begin(),selected.end(),f.name)==selected.end();}),requested_geometry.cut_features.end());
      auto plan=planner.plan(estimate_,requested_geometry,request,home,scene_);check();
      if(!plan)throw std::runtime_error("Cut geometry/IK produced no plan; see cut_ik events");
      if(!selected.empty())plan->segments.erase(std::remove_if(plan->segments.begin(),plan->segments.end(),[&](const auto& s){return std::find(selected.begin(),selected.end(),s.name)==selected.end();}),plan->segments.end());
      if(plan->segments.empty())throw std::runtime_error("No requested feature in geometry result");
      total=plan->segments.size();
      motion::CutGraphPlanner::Options graph_options;graph_options.tcp_link=tcp_;graph_options.return_home_between_cuts=true;graph_options.return_home_after_last_cut=true;
      graph_options.max_candidates_per_segment=parameter<int>("cut_sampling.max_candidates",32);
      graph_options.process_weight=parameter<double>("cut_cost.process_weight",1.);graph_options.transit_weight=parameter<double>("cut_cost.transit_weight",1.);
      graph_options.preferred_joint_travel_rad=parameter<double>("cut_cost.preferred_joint_travel_rad",1.57);graph_options.excess_travel_weight=parameter<double>("cut_cost.excess_travel_weight",2.);
      graph_options.max_transit_joint_travel_rad=parameter<double>("cut_cost.max_transit_joint_travel_rad",0.);
      motion::ProcessGeneratorOptions po;po.rank_transits_via_home=true;
      po.max_candidates_per_roll=parameter<int>("cut_sampling.max_candidates_per_roll",2);po.roll_samples=parameter<int>("cut_sampling.roll_samples",12);
      po.seeds_per_roll=parameter<int>("cut_sampling.seeds_per_roll",16);po.global_seeds_per_roll=parameter<int>("cut_sampling.global_seeds_per_roll",2);
      po.local_seed_radius_rad=parameter<double>("cut_sampling.local_seed_radius_rad",.35);po.local_ik_consistency_rad=parameter<double>("cut_sampling.local_ik_consistency_rad",.75);
      po.retention_transit_weight=graph_options.transit_weight;po.retention_process_weight=graph_options.process_weight;
      po.preferred_joint_travel_rad=graph_options.preferred_joint_travel_rad;po.excess_travel_weight=graph_options.excess_travel_weight;
      po.max_translation_step_m=.003;po.max_joint_step_rad=.20;po.max_candidates=graph_options.max_candidates_per_segment;
      motion::CutProcessTrajectoryGenerator generator(model_,group_name_,tcp_,po);
      for(const auto& segment:plan->segments) {
        check();active_feature_=segment.name;status("FEATURE "+active_feature_+" sampling");
        try {
          const auto generated=generator.generate(segment,home,scene_);check();const auto& st=generated.stats;
          std::ostringstream stats;stats<<"attempts="<<st.attempts<<" accepted="<<st.accepted<<" ik="<<st.ik_failures<<" collision="<<st.collision_failures<<" bounds="<<st.joint_limit_failures<<" jump="<<st.joint_jump_failures<<" tcp="<<st.tcp_error_failures<<" duplicates="<<st.duplicate_candidates;
          event("process_sampling",active_feature_,stats.str());status(active_feature_+" "+stats.str());
          motion::CutGraphPlanner graph(model_,group_name_,[&](const State& a,const State& b){return transit(a,b,home);},
            [&](const auto& seg,const auto& candidate)->std::optional<motion::SegmentMotionPlan> {
              check();if(candidate.approach.empty()||candidate.cut.empty()||candidate.retract.empty())return {};
              motion::SegmentMotionPlan out;auto a=linear(*candidate.approach.front(),*candidate.approach.back(),.01);if(!a)return {};out.approach=*a;
              const bool web=seg.type==hb_perception::ProfileCutFeatureType::Web;
              auto c=linear(endpoint(*a),*candidate.cut.back(),parameter<double>(web?"web_cut_speed_m_s":"cut_speed_m_s",web?.015:.008));if(!c)return {};out.cut=*c;
              auto r=linear(endpoint(*c),*candidate.retract.back(),.05);if(!r)return {};out.retract=*r;return out;
            },graph_options);
          motion::CutPlan single;single.profile_name=plan->profile_name;single.segments={segment};
          auto result=graph.planIndependent(single,{generated.candidates},home,"debug","fixture");check();
          if(result.features.empty()||!result.features[0].executable)throw std::runtime_error(result.features.empty()?"empty graph result":result.features[0].failure_reason);
          auto cut=*result.features[0].executable;
          cut.parameters.cut_speed_m_s=parameter<double>(segment.type==hb_perception::ProfileCutFeatureType::Web?"web_cut_speed_m_s":"cut_speed_m_s",segment.type==hb_perception::ProfileCutFeatureType::Web?.015:.008);
          cut.parameters.flange_lead_in_m=parameter<double>("flange_lead_in_m",.008);cut.parameters.flange_back_cut_enabled=parameter<bool>("flange_back_cut_enabled",true);
          cut.parameters.flange_back_cut_m=parameter<double>("flange_back_cut_m",.008);cut.parameters.flange_retry_extra_inboard_m=parameter<double>("flange_retry_extra_inboard_m",.001);
          cut.parameters.flange_lead_out_m=parameter<double>("flange_lead_out_m",.003);
          motion::addFlangeLeadIn(cut,segment.type,model_,group_name_,tcp_,velocity_,acceleration_);
          motion::addFlangeTail(cut,segment.type,true,model_,group_name_,tcp_,velocity_,acceleration_,[&](auto& s,const auto& target){check();return s.setFromIK(jmg,target,tcp_,.05);});
          savePlan(cut.name,"home_to_entry",cut.transit_in,scene_);savePlan(cut.name,"approach",cut.process.approach,scene_);
          savePlan(cut.name,"cut",cut.process.cut,scene_);savePlan(cut.name,"retract",cut.process.retract,scene_);
          if(cut.transit_out)savePlan(cut.name,"retract_to_home",*cut.transit_out,scene_);
          for(const auto& leg:std::vector<std::pair<std::string,std::optional<Plan>>>{{"backtrack",cut.flange_backtrack},{"forward",cut.flange_forward},{"conditional_reentry",cut.flange_reentry_forward},{"tail",cut.flange_tail},{"tail_return",cut.flange_tail_return}})
            if(leg.second)savePlan(cut.name,leg.first,*leg.second,scene_);
          hb_robot::recovery::State identity;identity.scene_id="offline_fixture"; // Identity only; never published or authorized.
          auto station=relocalizer_->planStation(cut,geometry_,estimate_,identity,"debug",cut.name,scene_,[this]{return canceled_.load();});
          savePlan(cut.name,"home_to_station",station.to_station,scene_);savePlan(cut.name,"station_to_entry",station.station_to_entry,scene_);
          savePlan(cut.name,"retract_to_station",station.exit_to_station,scene_);
          Plan home_leg;home_leg.start_state_=station.context.home_start;home_leg.trajectory_=station.context.home_trajectory;
          savePlan(cut.name,"station_to_home",home_leg,scene_);write(run_dir_/(cut.name+"_context.cdr"),station.context);
          ++solved;event("feature_result",cut.name,"complete_cut_camera_laser_graph");status("SOLVED "+cut.name);
        } catch(const std::exception& e) {check();event("feature_result",active_feature_,std::string("FAILED: ")+e.what());status("FAILED "+active_feature_+": "+e.what());}
      }
      succeeded_=solved==total;
    } catch(const std::exception& e) {error=e.what();event("run_failure",active_feature_,error);}
    std::ofstream result(run_dir_/"result.json");result<<"{\"scope\":"<<quoted(scope_)<<",\"complete\":"<<(succeeded_?"true":"false")<<",\"solved_features\":"<<solved<<",\"requested_features\":"<<total<<",\"error\":"<<quoted(error)<<",\"execution_permitted\":false}\n";
    publishMarkers(true);laser_pub_->publish(laserSweepMarkers(laser_attempts_,frame_,node_->now()));events_.close();status("FINISHED "+std::to_string(solved)+"/"+std::to_string(total)+" scope="+scope_+" "+error+" output="+run_dir_.string());
  }
  rclcpp::Node::SharedPtr node_;PrivateScenePlanner private_;std::unique_ptr<Group> group_;
  moveit::core::RobotModelConstPtr model_;planning_scene::PlanningScenePtr scene_;std::unique_ptr<CutRelocalizer> relocalizer_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  hb_robot_interfaces::msg::ProfileEstimate estimate_;hb_perception::ProfileModel geometry_;
  fs::path fixture_,run_dir_;std::string group_name_,tcp_,camera_,frame_,scope_,active_feature_;double velocity_,acceleration_;
  std::chrono::steady_clock::time_point last_markers_{},last_laser_{};
  std::ofstream events_;Markers markers_,selected_markers_;int marker_id_=0;std::vector<LaserSweepDiagnostic> laser_attempts_;
  std::atomic<bool> busy_{false},canceled_{false},finished_{false},succeeded_{false};std::thread worker_;
  rclcpp::Publisher<moveit_msgs::msg::PlanningScene>::SharedPtr scene_pub_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr preview_pub_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayRobotState>::SharedPtr state_pub_;
  rclcpp::Publisher<Markers>::SharedPtr markers_pub_,laser_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_,description_pub_;
  std::map<std::string,rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr> trajectory_pubs_;
  std::mutex publications_mutex_;moveit_msgs::msg::PlanningScene scene_message_;
  moveit_msgs::msg::DisplayTrajectory latest_preview_;
  std::map<std::string,moveit_msgs::msg::DisplayTrajectory> trajectory_messages_;
  std::map<std::string,size_t> trajectory_subscribers_;size_t scene_subscribers_=0,preview_subscribers_=0;
  rclcpp::TimerBase::SharedPtr discovery_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr plan_service_,cancel_service_;
  rclcpp::Service<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_service_;
};
}
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);int code=0;
  try {
    auto node=std::make_shared<rclcpp::Node>("cut_planning_debugger",rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    hb_robot_skills::PlanningDebugger debugger(node);rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);
    const bool autorun=node->has_parameter("autorun")&&node->get_parameter("autorun").as_bool();
    const bool once=node->has_parameter("run_once")&&node->get_parameter("run_once").as_bool();
    if(autorun||once)debugger.start();
    while(rclcpp::ok()) {executor.spin_once(std::chrono::milliseconds(50));if(once&&debugger.finished()){code=debugger.succeeded()?0:2;break;}}
  } catch(const std::exception& e){std::cerr<<"Planning debugger: "<<e.what()<<std::endl;code=1;}
  rclcpp::shutdown();return code;
}
