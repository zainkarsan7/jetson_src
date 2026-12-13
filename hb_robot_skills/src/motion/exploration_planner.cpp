#include "hb_robot_skills/inspection_station_view.hpp"
#include "hb_robot_skills/motion/profile_view_policy.hpp"
#include "hb_robot_skills/motion/profile_visibility.hpp"
#include "hb_robot_skills/motion/trajectory_validator.hpp"
#include "hb_robot_skills/motion/exploration_planner.hpp"
#include "hb_robot_skills/motion/exploration_types.hpp"
#include "hb_robot_skills/motion/planning_budget.hpp"

#include "moveit/kinematic_constraints/kinematic_constraint.h"
#include "moveit/kinematic_constraints/utils.h"

#include "moveit/robot_model/joint_model_group.h"
#include "rclcpp/rclcpp.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <random>
#include <iostream>
#include <array>

namespace hb_robot_skills::motion{

    namespace{
        // little function to make samples symmetric 
        std::vector<double> make_symmetric(double range, std::size_t count){

            if (count<=1 || range <= 0){
                return{0.0};

            }

            std::vector<double> vals;
            for (size_t i = 0; i<count; i++){
                double alpha = static_cast<double>(i)/static_cast<double>(count-1);

                vals.push_back(range  * 2.0 *alpha - range );
               
            }
            std::sort(vals.begin(),vals.end(), [](double a, double b){
                return std::abs(a)<std::abs(b);
            });
            return vals;
        };
    }

    ExplorationPlanner::ExplorationPlanner(
            moveit::core::RobotModelConstPtr robot_model,
            std::string planning_group,
            std::string camera_link
        ):
        robot_model_(std::move(robot_model)),
        joint_model_group_(nullptr),
        planning_group_(std::move(planning_group)),
        camera_link_(std::move(camera_link))

        {
            if(!robot_model_){
                throw std::invalid_argument("Exploration Planner: robot model null");

            }

            joint_model_group_ = robot_model_->getJointModelGroup(planning_group_);
            if(!joint_model_group_){
                throw std::invalid_argument("Exploration Planner: planning group doesnt exist");

            }

            if(!robot_model_->hasLinkModel(camera_link_)){
                throw std::invalid_argument("Exploration Planner: camera link doesnt exist");

            }
        }


        std::vector<Eigen::Isometry3d> ExplorationPlanner::generateNominalViews(
            const ExplorationRequest& request
        )const{

            std::vector<Eigen::Isometry3d>  views;

            if (request.num_viewpoints < 1){
                return views;
            }

            views.reserve(request.num_viewpoints * request.num_viewpoints);

            const auto xs = make_symmetric(request.range_x,request.num_viewpoints);
            const auto ys = make_symmetric(request.range_y,request.num_viewpoints);

            auto addView = [&](double rx,double ry){
                    Eigen::AngleAxisd Rx(rx,Eigen::Vector3d::UnitZ());
                    Eigen::AngleAxisd Ry(ry,Eigen::Vector3d::UnitY());
                    Eigen::Isometry3d T_view = request.center_pose;
                    T_view.linear() = request.center_pose.linear() * Rx.toRotationMatrix() * Ry.toRotationMatrix();
                    views.push_back(T_view);
            };
            for (std::size_t ix = 0; ix<xs.size(); ix++){
                const double rx = xs[ix];
                if (ix%2==0){
                    for (double ry: ys){
                        addView(rx,ry); 
                    } 
                }
                else{
                    for (auto it = ys.rbegin(); it!=ys.rend(); it++){
                    addView(rx,*it);
                }
                }
                
            }
            return views;
            
        }

        std::vector<ViewCandidate> ExplorationPlanner::generateCandidates(
            const Eigen::Isometry3d& nominal_pose,
            const ExplorationRequest& request
        )const{

            std::vector<ViewCandidate> candidates;
            if (!request.roll_axis.allFinite() || request.roll_axis.norm() < 1e-9 ||
                !std::isfinite(request.pos_tol) || request.pos_tol < 0 ||
                !std::isfinite(request.roll_tol) || request.roll_tol < 0 ||
                !request.link_from_view.matrix().allFinite())
                throw std::invalid_argument("Invalid exploration sampling frame or tolerance");
            if(request.optical_station_sampling) {
                if(!request.roll_axis.isApprox(Eigen::Vector3d::UnitZ(),1e-8))
                    throw std::invalid_argument("Inspection sampling requires optical +Z roll");
                for(const auto& sample:inspectionPoseSamples(nominal_pose,request.pos_tol,
                                                            request.roll_tol,request.num_candidates)) {
                    ViewCandidate candidate;
                    candidate.nominal_pose=nominal_pose;candidate.candidate_pose=sample.pose;
                    candidate.pos_error=sample.position_offset;candidate.roll_offset=sample.roll;
                    candidates.push_back(std::move(candidate));
                }
                return candidates;
            }
            /// make offsets 
            candidates.reserve(request.num_candidates);
            ViewCandidate nom;
            nom.candidate_pose = nominal_pose;
            nom.nominal_pose = nominal_pose;
            nom.pos_error = 0.0;
            nom.roll_offset = 0.0;
            candidates.push_back(nom);
            std::mt19937 rng(std::random_device{}());
            std::uniform_real_distribution<double> dist(-1.0,1.0);
            auto makeOffset = [&](double dp, double dr,ViewCandidate candidate){
                candidate.roll_offset = dr * dist(rng);
                Eigen::AngleAxisd Rdr(candidate.roll_offset,request.roll_axis.normalized());
                Eigen::Vector3d offset(dist(rng),dist(rng),dist(rng));
                candidate.candidate_pose = nominal_pose;
                candidate.nominal_pose = nominal_pose;
                if (offset.norm()>1e-9){
                    offset = offset.normalized() * std::cbrt(std::abs(dist(rng)))* dp;
                }
                candidate.candidate_pose.translation() += offset;


                candidate.candidate_pose.linear() = nominal_pose.linear() * Rdr.toRotationMatrix();
                candidate.pos_error = offset.norm();
                candidates.push_back(std::move(candidate));
            };

            for (size_t ic = 0; ic<request.num_candidates;ic++){
                ViewCandidate candidate;
                makeOffset(request.pos_tol,request.roll_tol,candidate);
            }
            
        
            std::sort(candidates.begin(),candidates.end(),
        [](const ViewCandidate& cand_a,const ViewCandidate& cand_b){
            const double score_a = cand_a.pos_error + 0.1 * std::abs(cand_a.roll_offset);
            const double score_b = cand_b.pos_error + 0.1 * std::abs(cand_b.roll_offset);
            return (score_a < score_b);

        });
        return candidates;
        
        }


        std::optional<ViewSolution> ExplorationPlanner::solveCandidate(const moveit::core::RobotState& seed_state,
            const ViewCandidate& candidate,
            const ExplorationRequest& request,
            bool* bounds_rejected
        )const{
            if(bounds_rejected) *bounds_rejected=false;
            moveit::core::RobotState state(seed_state);
            std::vector<double> consistency_limits(joint_model_group_->getVariableCount(),
            request.joint_delta);
            const bool found = state.setFromIK(joint_model_group_,
                candidate.candidate_pose * request.link_from_view.inverse(),
                camera_link_,
                consistency_limits,
                request.ik_timeout
            );
            
            if(!found){
                return std::nullopt;
            }

            state.update();

            if(!state.satisfiesBounds(joint_model_group_)){
                if(bounds_rejected) *bounds_rejected=true;
                return std::nullopt;
            }
            ViewSolution solution(state);
            solution.cam_pose = state.getGlobalLinkTransform(camera_link_) * request.link_from_view;
            solution.motion_cost = scoreSoln(seed_state,state);
            solution.nominal_pose = candidate.nominal_pose;
            

            return solution;
        }

        ExplorationPlanner::SamplingResult ExplorationPlanner::sampleViews(
            const std::vector<moveit::core::RobotState>& seeds,
            const Eigen::Isometry3d& nominal_pose,
            const ExplorationRequest& request,
            const planning_scene::PlanningSceneConstPtr& scene,
            std::size_t max_solutions,
            const std::function<bool(const Eigen::Isometry3d&)>& view_valid,
            const std::function<bool()>& stopped) const {
            if (!scene || seeds.empty() || max_solutions == 0)
                throw std::invalid_argument("View sampling needs scene, seeds and a solution limit");
            SamplingResult result;
            const auto candidates = generateCandidates(nominal_pose, request);
            result.candidates = candidates.size();
            for (const auto& candidate : candidates) {
                if (stopped && stopped()) { result.stopped = true; return result; }
                if (view_valid && !view_valid(candidate.candidate_pose)) {
                    ++result.view_rejected;++result.target_view_rejected;
                    continue;
                }
                for (const auto& seed : seeds) {
                    if (stopped && stopped()) { result.stopped = true; return result; }
                    ++result.ik_attempts;
                    bool bounds_rejected=false;
                    auto solution = solveCandidate(seed, candidate, request,&bounds_rejected);
                    if (!solution) {
                        ++result.ik_failed;
                        if(bounds_rejected) ++result.joint_bounds_rejected;else ++result.ik_no_solution;
                        continue;
                    }
                    if (!scene->isStateFeasible(solution->robot_state)) {
                        ++result.collision_rejected;++result.feasibility_rejected;continue;
                    }
                    if (scene->isStateColliding(solution->robot_state, planning_group_)) {
                        ++result.collision_rejected;
                        if(result.first_collision_pair.empty()) {
                            collision_detection::CollisionRequest req;collision_detection::CollisionResult res;
                            req.group_name=planning_group_;req.contacts=true;req.max_contacts=1;
                            scene->checkCollision(req,res,solution->robot_state);
                            if(!res.contacts.empty()) result.first_collision_pair=
                                res.contacts.begin()->first.first+"/"+res.contacts.begin()->first.second;
                        }
                        continue;
                    }
                    if (view_valid && !view_valid(solution->cam_pose)) {
                        ++result.view_rejected;++result.solved_view_rejected;
                        continue;
                    }
                    const bool duplicate = std::any_of(result.views.begin(), result.views.end(),
                        [&](const auto& old) {
                            return old.robot_state.distance(solution->robot_state, joint_model_group_) < 0.02;
                        });
                    if (duplicate) { ++result.duplicates; continue; }
                    result.views.push_back(std::move(*solution));
                    if (result.views.size() >= max_solutions) return result;
                }
            }
            return result;
        }

        ExplorationPlanner::SweepSamplingResult ExplorationPlanner::sampleSweep(
            const std::vector<IKSeed>& seeds,
            const std::vector<Eigen::Isometry3d>& nominal_poses,
            const ExplorationRequest& request,
            const planning_scene::PlanningSceneConstPtr& scene,
            std::size_t max_solutions, double local_consistency, double station_joint_step,
            const std::function<bool(std::size_t, const Eigen::Isometry3d&)>& view_valid,
            const std::function<bool()>& stopped,
            const std::function<bool(std::size_t, const moveit::core::RobotState&)>& state_valid) const {
            if (!scene || seeds.empty() || nominal_poses.empty() || !max_solutions ||
                !std::isfinite(local_consistency) || local_consistency <= 0 ||
                !std::isfinite(station_joint_step) || station_joint_step <= 0)
                throw std::invalid_argument("Invalid inspection sweep request");
            SweepSamplingResult result;
            const auto middle = nominal_poses.size()/2;
            const auto& nominal = nominal_poses[middle];
            // As in cutting, explore structured rolls before positional jitter.
            auto jittered = generateCandidates(nominal, request);
            std::vector<ViewCandidate> candidates{jittered.front()};
            const auto add_roll = [&](double roll) {
                if (std::abs(roll)>request.roll_tol || candidates.size()>=request.num_candidates+1 ||
                    std::any_of(candidates.begin(), candidates.end(), [&](const auto& old) {
                        return std::abs(old.roll_offset-roll)<1e-3;
                    })) return;
                auto candidate = jittered.front();
                candidate.roll_offset = roll;
                candidate.candidate_pose.linear() *= Eigen::AngleAxisd(
                    roll, request.roll_axis.normalized()).toRotationMatrix();
                candidates.push_back(std::move(candidate));
            };
            // Carry over a useful optical roll from cut/retract and named
            // postures without reusing their camera position or viewing ray.
            for (const auto& seed : seeds) {
                const Eigen::Matrix3d relative = nominal.linear().transpose() *
                    (seed.state.getGlobalLinkTransform(camera_link_)*request.link_from_view).linear();
                const Eigen::Vector3d axis = request.roll_axis.normalized();
                const Eigen::Vector3d x = axis.unitOrthogonal();
                const Eigen::Vector3d y = axis.cross(x);
                const Eigen::Vector3d projected = relative*x;
                if (std::hypot(projected.dot(x),projected.dot(y))>1e-6)
                    add_roll(std::atan2(projected.dot(y),projected.dot(x)));
            }
            for (double fraction : {1.0, -1.0, 0.5, -0.5, 0.25, -0.25, 0.75, -0.75}) {
                if (candidates.size() >= request.num_candidates+1) break;
                add_roll(fraction*request.roll_tol);
            }
            for (std::size_t i=1; i<jittered.size() && candidates.size()<request.num_candidates+1; ++i)
                candidates.push_back(std::move(jittered[i]));
            if(request.optical_station_sampling) {
                // Keep nearby joint seeds' exact image rolls, then spend the
                // remaining finite budget on the structured position search.
                candidates.resize(std::min<std::size_t>(candidates.size(),8));
                for(auto candidate:generateCandidates(nominal,request)) {
                    if(candidates.size()>=request.num_candidates+1) break;
                    if(std::none_of(candidates.begin(),candidates.end(),[&](const auto& old){
                        return old.candidate_pose.matrix().isApprox(candidate.candidate_pose.matrix(),1e-8);}))
                        candidates.push_back(std::move(candidate));
                }
            }
            result.stats.candidates = candidates.size();
            const auto interrupted = [&] {
                if (stopped && stopped()) { result.stats.stopped = true; return true; }
                PlanningBudgetScope::check("inspection sweep IK");
                return false;
            };
            const auto solve = [&](const moveit::core::RobotState& seed, const ViewCandidate& candidate,
                                   std::size_t index, double consistency) -> std::optional<ViewSolution> {
                ++result.stats.ik_attempts;
                auto local = request;
                local.joint_delta = consistency;
                local.ik_timeout = PlanningBudgetScope::slice(request.ik_timeout, "inspection IK");
                auto solution = solveCandidate(seed, candidate, local);
                if (!solution ||
                    (solution->cam_pose.translation()-candidate.candidate_pose.translation()).norm()>0.001 ||
                    Eigen::Quaterniond(solution->cam_pose.linear()).angularDistance(
                        Eigen::Quaterniond(candidate.candidate_pose.linear()))>0.02) {
                    ++result.stats.ik_failed; return std::nullopt;
                }
                if (!scene->isStateFeasible(solution->robot_state) || scene->isStateColliding(solution->robot_state, planning_group_)) {
                    ++result.stats.collision_rejected; return std::nullopt;
                }
                if (state_valid && !state_valid(index,solution->robot_state)) {
                    ++result.stats.joint_rejected; return std::nullopt;
                }
                if (view_valid && !view_valid(index, solution->cam_pose)) {
                    ++result.stats.view_rejected; return std::nullopt;
                }
                return solution;
            };
            for (const auto& candidate : candidates) {
                std::size_t accepted_at_pose = 0;
                bool explored_global = std::none_of(seeds.begin(),seeds.end(),
                    [](const auto& seed) { return seed.global; });
                for (const auto& seed : seeds) {
                    if (accepted_at_pose>=2 && explored_global) break;
                    if (interrupted()) return result;
                    explored_global = explored_global || seed.global;
                    auto center = solve(seed.state, candidate, middle,
                        seed.constrain ? local_consistency : request.joint_delta);
                    if (!center) continue;
                    if (std::any_of(result.sweeps.begin(), result.sweeps.end(), [&](const auto& old) {
                        return old[middle].robot_state.distance(center->robot_state, joint_model_group_)<0.15;
                    })) { ++result.stats.duplicates; continue; }
                    std::vector<ViewSolution> sweep(nominal_poses.size(), *center);
                    const Eigen::Isometry3d offset = nominal.inverse()*center->cam_pose;
                    bool complete = true;
                    // Continue outward from the same middle branch in BOTH directions.
                    for (int direction : {-1, 1}) {
                        auto previous = middle;
                        for (int i=static_cast<int>(middle)+direction;
                             i>=0 && i<static_cast<int>(nominal_poses.size()); i+=direction) {
                            if (interrupted()) return result;
                            ViewCandidate target;
                            target.nominal_pose = nominal_poses[i];
                            target.candidate_pose = nominal_poses[i]*offset;
                            auto next = solve(sweep[previous].robot_state, target, i, station_joint_step);
                            if (next) {
                                for (const auto& variable : joint_model_group_->getVariableNames()) {
                                    if (std::abs(next->robot_state.getVariablePosition(variable) -
                                        sweep[previous].robot_state.getVariablePosition(variable))>station_joint_step) {
                                        next.reset(); break;
                                    }
                                }
                            }
                            if (!next) { complete = false; break; }
                            sweep[i] = std::move(*next);
                            previous = static_cast<std::size_t>(i);
                        }
                        if (!complete) break;
                    }
                    if (!complete) { ++result.continuation_failed; continue; }
                    result.sweeps.push_back(std::move(sweep));
                    if (result.sweeps.size()>=max_solutions) return result;
                    // Retain roll diversity, but let a global seed compete
                    // even when two local branches already passed.
                    ++accepted_at_pose;
                }
            }
            return result;
        }

        std::optional<ViewSolution> ExplorationPlanner::solveView(const moveit::core::RobotState& seed_state,
            const Eigen::Isometry3d& nominal_pose,
            const ExplorationRequest& request)const{

                auto candidates = ExplorationPlanner::generateCandidates(
                    nominal_pose,request);
                
                
                std::optional<ViewSolution> best_soln;
                uint8_t found_solutions= 0;
                for(const auto &cand : candidates){
                        auto viewSol = ExplorationPlanner::solveCandidate(
                            seed_state,
                            cand, request);
                        if(!viewSol){
                            

                            continue;
                        } 
                        found_solutions+=1;
                        if(!best_soln || viewSol->motion_cost < best_soln->motion_cost){
                            best_soln = std::move(viewSol);
                        }

                }

                RCLCPP_INFO(rclcpp::get_logger("ExplorationPlanner"),"View : %d/%zu solutions/candidates",found_solutions,candidates.size());
                return best_soln;
            }

        double ExplorationPlanner::scoreSoln(
            const moveit::core::RobotState& state_from, 
            const moveit::core::RobotState& state_to
        ) const{
            std::vector<double> q_from;
            std::vector<double> q_to;

            state_from.copyJointGroupPositions(joint_model_group_,q_from);
            state_to.copyJointGroupPositions(joint_model_group_,q_to);
            double sq_q_delta= 0.0;

            for (size_t i = 0; i<q_from.size(); i++){
                const double q_delta = q_to[i] - q_from[i];

                sq_q_delta += q_delta *q_delta;
            }
            return std::sqrt(sq_q_delta);

        }


        ExplorationPlan ExplorationPlanner::plan(
            const moveit::core::RobotState& start_state,
            const ExplorationRequest& request
        ) const{
            ExplorationPlan result;
            
            auto nom_views  = ExplorationPlanner::generateNominalViews(request);

            result.n_requested_views = nom_views.size();
            moveit::core::RobotState seed = start_state;
            for (auto const & view: nom_views){
                // candidates are generated in this function
                auto best_view_soln = ExplorationPlanner::solveView(
                    seed, view,request);
                if (!best_view_soln){
                    continue;
                }
                seed = best_view_soln->robot_state;
                result.views.push_back(*best_view_soln);
                result.n_succeeded_views ++;
            }
            return result;
        }


        //NBV STUFF 

        NBVPlanner::NBVPlanner(
            moveit::core::RobotModelConstPtr robot_model,
            std::string planning_group,
            std::string camera_link
        ):
        robot_model_(std::move(robot_model)),
        joint_model_group_(nullptr),
        planning_group_(std::move(planning_group)),
        camera_link_(std::move(camera_link))

        {
            if(!robot_model_){
                throw std::invalid_argument("NBV Planner: robot model null");

            }

            joint_model_group_ = robot_model_->getJointModelGroup(planning_group_);
            if(!joint_model_group_){
                throw std::invalid_argument("NBV Planner: planning group doesnt exist");

            }

            if(!robot_model_->hasLinkModel(camera_link_)){
                throw std::invalid_argument("NBV Planner: camera link doesnt exist");

            }
        }

        std::vector<ProfileViewCandidate>
NBVPlanner::debugCandidates(
    const ProfileInspectionRequest& request,
    const hb_perception::ProfileMatch& profile_estimate) const
{
    return generateCandidates(request, profile_estimate);
}


         std::vector<ProfileViewCandidate> NBVPlanner::generateCandidates(
        const ProfileInspectionRequest& request,
        const hb_perception::ProfileMatch& profile_estimate
    )const{

        std::vector<ProfileViewCandidate> result;
        for (const auto& pose:sampleProfileCameraPoses(request).poses) {
            ProfileViewCandidate candidate;
            candidate.nominal_cam_pose=pose;
            candidate.view_constraints=makePoseConstraints(request,candidate);
            result.push_back(candidate);
            if (result.size()>=request.num_candidates) break;
        }
        return result;

    }


double NBVPlanner::predictedCoverageGain(
    const ProfileInspectionRequest& request,
    const Eigen::Isometry3d& camera_pose,
    const hb_perception::ProfileObservationModel& observation)const{

        double gain = 0.0;

        const auto& samples = observation.coverage();
        if (samples.empty()) return gain;
        SectionEdges edges;
        for(const auto& primitive:observation.match().profile.boundary) {
            if(const auto* line=std::get_if<hb_perception::LineSegment2D>(&primitive))
                edges.emplace_back(line->a.cast<double>(),line->b.cast<double>());
            else return 0.0; // Do not claim visibility for unsupported curved sections.
        }
        const auto visible=[&](const Eigen::Isometry3d& pose,const Eigen::Vector3d& point,
                               const Eigen::Vector3d& normal,const Eigen::Vector2d& local) {
            if(!profileInFrustum(pose,point,request.horizontal_fov_rad,request.vertical_fov_rad,request.depth_range)) return false;
            if(normal.dot(pose.translation()-point)<=0) return false;
            const Eigen::Vector3d camera_local=request.world_from_member.inverse()*pose.translation();
            return profileRayVisible(camera_local.head<2>(),local,edges);
        };
        const Eigen::Vector3d& camera = camera_pose.translation();
        for (const auto& sample: samples){

            // const Eigen::Vector2f p_sample = observation.match().transform* sample.position;

            const Eigen::Vector3d p_local(sample.position.x(),
        sample.position.y(),0.0);
        
            const Eigen::Vector3d p_world = request.world_from_member * p_local;
            Eigen::Vector3d n_local(sample.normal.x(),sample.normal.y(),0.0);
            Eigen::Vector3d n_world = request.world_from_member.linear() * n_local;
            if(n_world.norm() <1e-8){
                continue;
            }
            n_world.normalize();
            if(!visible(camera_pose,p_world,n_world,p_local.head<2>())) continue;

            Eigen::Vector3d toward_cam = camera - p_world;

            if(toward_cam.norm() < 1e-8) continue;
            toward_cam.normalize();
            const double facing = std::max(0.0,n_world.dot(toward_cam));


            // const double incidence = n_world.dot(toward_cam);



            const double missing = 1.0 - std::clamp(static_cast<double>(sample.support),0.0,1.0);
            double novelty=1.0;
            for(const auto& previous:request.visited_camera_poses) {
                if(!visible(previous,p_world,n_world,p_local.head<2>())) continue;
                const auto old_ray=(previous.translation()-p_world).normalized();
                const double angle=std::acos(std::clamp(old_ray.dot(toward_cam),-1.0,1.0));
                const double fraction=std::clamp(angle/request.novelty_angle_rad,0.0,1.0);
                novelty=std::min(novelty,fraction*fraction);
            }
            gain += missing * facing * novelty;


        }
        return gain/static_cast<double>(samples.size());

    }




//     std::optional<ProfileViewSolution> NBVPlanner::plan(
//     const moveit::core::RobotState& start_state,
//     const ProfileInspectionRequest& request,
//     const hb_perception::ProfileObservationModel& observed_profile,
//     const planning_scene::PlanningSceneConstPtr& p_scene
// )const{

//     const auto candidates = generateCandidates(request,observed_profile.match());
//     std::optional<ProfileViewSolution> best;
//     double best_score = -std::numeric_limits<double>::infinity();

//     for (const auto& cand : candidates){
//         auto soln = solveViewConstraints(start_state,cand,request,p_scene);
//         if(!soln){
//             std::cerr<<"solution not found"<<std::endl;
//             continue;
//         }
//         soln->candidate.predicted_gain = predictedInformationGain(request,*soln,observed_profile);
//         soln->candidate.total_score = 10 * soln->candidate.predicted_gain - 0.15 * soln->candidate.motion_cost;
//         std::cout<<"candidate gain: "<<soln->candidate.predicted_gain<<" motion cost: "<<soln->candidate.motion_cost<<" total score: "<< soln->candidate.total_score<<std::endl;
//         const double score = soln->candidate.predicted_gain; // -0.15*soln->candidate.motion_cost;
//         if(score>best_score){
//             best_score = score;
//             best = std::move(soln);
//         }
//     }
//     return best;

// }



std::optional<ProfileViewSolution> NBVPlanner::plan(
    const moveit::core::RobotState& start_state,
    const ProfileInspectionRequest& request,
    const hb_perception::ProfileObservationModel& observed_profile,
    const planning_scene::PlanningSceneConstPtr& p_scene
) const
{
    const auto candidates =
        generateCandidates(
            request,
            observed_profile.match());

    const auto sampling=sampleProfileCameraPoses(request);
    RCLCPP_INFO(rclcpp::get_logger("NBVPlanner"),
        "[NBV SAMPLING] tested=%zu candidates=%zu envelope_rejected=%zu diversity_rejected=%zu orientation_rejected=%zu "
        "requested_radius_m=%.3f home_distance_m=%.3f sample_home_distance=%d home_bound_m=%.3f depth_range_m=%.3f",
        sampling.tested,candidates.size(),sampling.envelope_rejected,sampling.diversity_rejected,sampling.orientation_rejected,
        request.cam_dist,(request.reference_camera_pose.translation()-request.target_world).norm(),
        static_cast<int>(request.sample_home_distance),request.max_home_distance_m,request.depth_range);
    std::size_t ik_rejected=0, travel_rejected=0, gain_rejected=0, scored=0;

    std::optional<ProfileViewSolution> best;

    double best_score =
        -std::numeric_limits<double>::infinity();

    // Initial conservative limits for inspection.
    const double max_joint_delta_rad = request.max_step_joint_delta;
    const double max_total_joint_delta_rad = request.max_step_joint_total;

    double gain_weight = request.exploration_weight;
    double motion_weight = request.motion_weight;

    std::vector<double> q_start;

    start_state.copyJointGroupPositions(
        joint_model_group_,
        q_start);

    for (const auto& candidate : candidates)
    {
        auto solution =
            solveViewConstraints(
                start_state,
                candidate,
                request,
                p_scene);

        if (!solution) {++ik_rejected;continue;}

        std::vector<double> q_target;

        solution->robot_state.copyJointGroupPositions(
            joint_model_group_,
            q_target);

        if (q_target.size() != q_start.size()) {++travel_rejected;continue;}

        double total_travel = 0.0;
        double maximum_joint_travel = 0.0;

        for (std::size_t i = 0;
             i < q_start.size();
             ++i)
        {
            const double delta =
                std::abs(q_target[i] - q_start[i]);

            if (!std::isfinite(delta))
            {
                total_travel =
                    std::numeric_limits<double>::infinity();
                break;
            }

            total_travel += delta;

            maximum_joint_travel =
                std::max(
                    maximum_joint_travel,
                    delta);
        }

        // A good camera viewpoint is not useful if
        // reaching it requires excessive joint motion.
        if (maximum_joint_travel >
                max_joint_delta_rad ||
            total_travel >
                max_total_joint_delta_rad)
        {
            ++travel_rejected;
            RCLCPP_DEBUG(
                rclcpp::get_logger("NBVPlanner"),
                "Reject NBV: joint travel "
                "total=%.3f max=%.3f",
                total_travel,
                maximum_joint_travel);

            continue;
        }

        const double gain =
            predictedInformationGain(
                request,
                *solution,
                observed_profile);

        if (!std::isfinite(gain)) {++gain_rejected;continue;}
        if(gain<request.min_information_gain) {
            ++gain_rejected;
            RCLCPP_INFO(rclcpp::get_logger("NBVPlanner"),
                "[NBV GAIN REJECT] visible_novel_gain=%.4f minimum=%.4f",gain,request.min_information_gain);
            continue;
        }

        // Same basic philosophy as transit_planner:
        // discourage concentration of motion
        // in a single joint.
        constexpr double preferred_joint_travel = 0.5;
        constexpr double excess_weight = 8.0;

        const double excess =
            std::max(
                0.0,
                maximum_joint_travel -
                    preferred_joint_travel);

        const double motion_cost =
            total_travel +
            2.0 * maximum_joint_travel +
            excess_weight * excess * excess;

        const double separation = nearestViewSeparation(request,solution->candidate.actual_cam_pose);
        double home_cost=0.0;
        for (std::size_t i=0; i<q_target.size(); ++i)
            home_cost+=std::abs(q_target[i]-request.home_joints[i]);
        const double score = gain_weight*gain + request.diversity_weight*separation -
            motion_weight*(motion_cost+0.5*home_cost);

        ++scored;
        solution->candidate.predicted_gain = gain;
        solution->candidate.motion_cost = motion_cost;
        solution->candidate.total_score = score;

        RCLCPP_INFO(
            rclcpp::get_logger("NBVPlanner"),
            "NBV candidate: gain=%.4f "
            "joint_total=%.3f joint_max=%.3f "
            "cost=%.3f score=%.3f separation_deg=%.1f home_total=%.3f",
            gain,
            total_travel,
            maximum_joint_travel,
            motion_cost,
            score, separation*180.0/M_PI, home_cost);

        if (score > best_score)
        {
            best_score = score;
            best = std::move(solution);
        }
    }

    RCLCPP_INFO(rclcpp::get_logger("NBVPlanner"),
        "[NBV SEARCH] candidates=%zu sample_search_failed=%zu travel_rejected=%zu gain_rejected=%zu scored=%zu selected=%d",
        candidates.size(),ik_rejected,travel_rejected,gain_rejected,scored,static_cast<int>(best.has_value()));
    if (!best)
    {
        RCLCPP_WARN(
            rclcpp::get_logger("NBVPlanner"),
            "No NBV candidate satisfies "
            "home/step/orbit/diversity limits or IK/collision checks");
    }

    return best;
}


double NBVPlanner::predictedInformationGain(
        const ProfileInspectionRequest& request,
        const ProfileViewSolution& solution,
        const hb_perception::ProfileObservationModel& observation
    )const{

        return predictedCoverageGain(request,solution.candidate.actual_cam_pose,observation);
        

    }


moveit_msgs::msg::Constraints NBVPlanner::makePoseConstraints(
            const ProfileInspectionRequest& request,
            const ProfileViewCandidate candidate
        )const{
            moveit_msgs::msg::Constraints constraints;
            const std::string& ref_frame = robot_model_->getModelFrame();

            moveit_msgs::msg::PositionConstraint pos_constraint;
            pos_constraint.header.frame_id = ref_frame;
            pos_constraint.link_name = camera_link_;
            pos_constraint.weight = 1.0;
            pos_constraint.target_point_offset.x=0.0;
            pos_constraint.target_point_offset.y=0.0;
            pos_constraint.target_point_offset.z=0.0;


            shape_msgs::msg::SolidPrimitive sphere;
            sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
            sphere.dimensions.resize(1);
            sphere.dimensions[shape_msgs::msg::SolidPrimitive::SPHERE_RADIUS] = request.pos_tol;
            geometry_msgs::msg::Pose sphere_pose;
            sphere_pose.position.x = candidate.nominal_cam_pose.translation().x();
            sphere_pose.position.y = candidate.nominal_cam_pose.translation().y();
            sphere_pose.position.z = candidate.nominal_cam_pose.translation().z();
            sphere_pose.orientation.w = 1.0;

            pos_constraint.constraint_region.primitives.push_back(sphere);
            pos_constraint.constraint_region.primitive_poses.push_back(sphere_pose);

            constraints.position_constraints.push_back(pos_constraint);
   

            //orientation stuff
            moveit_msgs::msg::OrientationConstraint orn_constraint;
            orn_constraint.header.frame_id = ref_frame;
            orn_constraint.link_name = camera_link_;

            const Eigen::Quaterniond q(candidate.nominal_cam_pose.linear());
            orn_constraint.orientation.x = q.x();
            orn_constraint.orientation.y = q.y();
            orn_constraint.orientation.z = q.z();
            orn_constraint.orientation.w = q.w();

            orn_constraint.absolute_x_axis_tolerance = request.roll_tol;
            orn_constraint.absolute_y_axis_tolerance = request.ang_tol;
            orn_constraint.absolute_z_axis_tolerance = request.ang_tol;

            orn_constraint.parameterization = moveit_msgs::msg::OrientationConstraint::ROTATION_VECTOR;
            orn_constraint.weight = 1.0;
            constraints.orientation_constraints.push_back(orn_constraint);
            return constraints;

        }



bool NBVPlanner::sampleConstraint(const moveit_msgs::msg::Constraints& constraints,
            moveit::core::RobotState& state,
            const moveit::core::RobotState& reference_state,
            const planning_scene::PlanningSceneConstPtr& p_scene,
            const ProfileInspectionRequest& request
            )const{

                if(!p_scene){
                    RCLCPP_WARN(rclcpp::get_logger("NBVPlanner"),"[NBV IK] failed=planning_scene_unavailable");
                    return false;
                }
                moveit::core::RobotState clean_reference(reference_state);
                clean_reference.update();

                auto sampler = constraint_samplers::ConstraintSamplerManager::selectDefaultSampler(
                    p_scene,
                    planning_group_,
                    constraints
                );


                if (!sampler || !sampler->isValid()) {
                    RCLCPP_WARN(rclcpp::get_logger("NBVPlanner"),"[NBV IK] failed=constraint_sampler_unavailable");
                    return false;
                }

        


                auto ik_sampler = std::dynamic_pointer_cast<constraint_samplers::IKConstraintSampler>(sampler);
                if(!ik_sampler){
                    RCLCPP_WARN(rclcpp::get_logger("NBVPlanner"),"[NBV IK] failed=non_ik_sampler");
                    return false;
                }

                moveit::core::RobotState best(clean_reference);
                double best_cost  =std::numeric_limits<double>::infinity();
                double highest_cost = 0.0;
                bool found = false;
                kinematic_constraints::KinematicConstraintSet constraint_set(robot_model_);

                std::size_t pose_failed=0,ik_failed=0,bounds_failed=0,collision_failed=0,
                    constraints_failed=0,home_failed=0,step_failed=0,view_failed=0,diversity_failed=0,accepted=0;
                for (unsigned int i=0; i<request.num_samples; i++){
                   
                    Eigen::Vector3d cand_position;
                    Eigen::Quaterniond cand_orn;



                    if(!ik_sampler->samplePose(cand_position, cand_orn, clean_reference,1)){
                        
                        ++pose_failed;
                        continue;
                    } 
                    Eigen::Isometry3d cand_pose = Eigen::Isometry3d::Identity();
                    cand_pose.translation() = cand_position;
                    cand_pose.linear() = cand_orn.toRotationMatrix();
                    moveit::core::RobotState ik_candidate(clean_reference);
                    std::vector<double> consistency_limits(joint_model_group_->getVariableCount(),
                    request.max_step_joint_delta);
                    if(!ik_candidate.setFromIK(joint_model_group_,cand_pose,camera_link_,consistency_limits,request.ik_timeout)){
                        ++ik_failed;
                        continue;
                    }
                    ik_candidate.update();

                    if(!ik_candidate.satisfiesBounds(joint_model_group_)) {++bounds_failed;continue;}
                    if(!p_scene->isStateFeasible(ik_candidate)||p_scene->isStateColliding(ik_candidate,planning_group_)) {++collision_failed;continue;}
                    if(!p_scene->isStateConstrained(ik_candidate,constraints)) {++constraints_failed;continue;}


                    std::vector<double> q, previous;
                    ik_candidate.copyJointGroupPositions(joint_model_group_,q);
                    clean_reference.copyJointGroupPositions(joint_model_group_,previous);
                    if (!withinJointEnvelope(q,request.home_joints,request.max_home_joint_delta,request.max_home_joint_total)) {++home_failed;continue;}
                    if (!withinJointEnvelope(q,previous,request.max_step_joint_delta,request.max_step_joint_total)) {++step_failed;continue;}
                    const auto& actual=ik_candidate.getGlobalLinkTransform(camera_link_);
                    if (!withinProfileViewEnvelope(request,actual)) {++view_failed;continue;}
                    if (nearestViewSeparation(request,actual)<request.min_view_separation_rad) {++diversity_failed;continue;}
                    ++accepted;
                    double cost = dq_cost(clean_reference, ik_candidate, joint_model_group_);
                    if (cost<best_cost){
                        best_cost = cost;
                        best = ik_candidate;
                        found = true;
                    }
                    if (cost>highest_cost) highest_cost = cost;

                }
                RCLCPP_INFO(rclcpp::get_logger("NBVPlanner"),
                    "[NBV IK] samples=%zu accepted=%zu pose_sample=%zu ik_no_solution=%zu joint_bounds=%zu collision=%zu "
                    "pose_constraints=%zu home_joint_limit=%zu step_joint_limit=%zu camera_envelope=%zu view_separation=%zu; search failure is not proof of unreachability",
                    request.num_samples,accepted,pose_failed,ik_failed,bounds_failed,collision_failed,constraints_failed,
                    home_failed,step_failed,view_failed,diversity_failed);
                if(!found) return false;

            state = best;
            return true;

            }


 std::optional<ProfileViewSolution> NBVPlanner::solveViewConstraints(
    const moveit::core::RobotState& seed_state,
            const ProfileViewCandidate& candidate,
            const ProfileInspectionRequest& request,
            const planning_scene::PlanningSceneConstPtr& p_scene
        )const{

            moveit::core::RobotState state(seed_state);

            if(!sampleConstraint(candidate.view_constraints,
                    state,
                    seed_state,
                    p_scene,
                    request)){

                    return std::nullopt;
                }
            state.update();

            if(!state.satisfiesBounds(joint_model_group_)){
                return std::nullopt;
            }
            ProfileViewSolution solution(state);
            solution.candidate = candidate;
            solution.candidate.actual_cam_pose = state.getGlobalLinkTransform(camera_link_);
            solution.candidate.motion_cost = dq_cost(seed_state, state, joint_model_group_);
            
            return solution;
        }
     
 }
