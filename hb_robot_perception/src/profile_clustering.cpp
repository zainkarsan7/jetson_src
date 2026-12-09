#include "hb_robot_perception/profile_clustering.hpp"
#include <pcl/kdtree/kdtree_flann.h>
#include <algorithm>
#include <map>
#include <sstream>
#include <stdexcept>

namespace hb_perception {
double profileConnectionRadius(const ProfileModel& profile, double scale) {
    if (!std::isfinite(scale) || scale<0 || !std::isfinite(profile.height) ||
        !std::isfinite(profile.width) || profile.height<=0 || profile.width<=0)
        throw std::invalid_argument("Invalid profile clustering scale/dimensions");
    return std::max(0.04,scale*std::hypot(double(profile.height),double(profile.width)));
}

std::vector<ProfileClusterProposal> profileClusterProposals(
    const std::vector<WorkpieceModel>& clusters, const std::vector<ProfileModel>& profiles, double scale) {
    if (clusters.empty()) return {};
    pcl::KdTreeFLANN<PointT> tree;tree.setInputCloud(clusters.front().cloud);
    std::vector<double> gaps(clusters.size(),0);
    for (std::size_t i=1;i<clusters.size();++i) {
        double gap2=std::numeric_limits<double>::infinity();
        std::vector<int> index(1);std::vector<float> distance(1);
        for (const auto& point:*clusters[i].cloud)
            if (tree.nearestKSearch(point,1,index,distance)>0) gap2=std::min(gap2,double(distance[0]));
        gaps[i]=std::sqrt(gap2);
    }
    std::map<std::vector<std::size_t>,ProfileClusterProposal> unique;
    for (const auto& profile:profiles) {
        ProfileClusterProposal proposal;proposal.radius_m=profileConnectionRadius(profile,scale);
        proposal.components={0};
        // Anchor every addition to the original cluster. Do not chain through
        // successively more distant fixtures merely because their gaps are small.
        for (std::size_t i=1;i<clusters.size();++i) if (gaps[i]<=proposal.radius_m) {
            proposal.components.push_back(i);proposal.max_gap_m=std::max(proposal.max_gap_m,gaps[i]);
        }
        if (proposal.components.size()<2) continue;
        const auto it=unique.find(proposal.components);
        if (it==unique.end() || proposal.radius_m<it->second.radius_m) unique[proposal.components]=proposal;
        // A nearby unrelated fixture must not veto an otherwise useful pair.
        for (auto id:proposal.components) if (id) {
            ProfileClusterProposal pair{{0,id},proposal.radius_m,gaps[id]};
            const auto existing=unique.find(pair.components);
            if (existing==unique.end() || pair.radius_m<existing->second.radius_m) unique[pair.components]=pair;
        }
    }
    std::vector<ProfileClusterProposal> result;
    for (auto& item:unique) result.push_back(std::move(item.second));
    return result;
}

namespace {
struct Sample {std::vector<Eigen::Vector3f> points,normals;double weight=0;};
Sample sample(const WorkpieceModel& model) {
    AxisDiagnostics normals;
    WorkpieceExtractor().estimateAxisFromNormals(model.cloud,0.025f,&normals);
    Sample result;result.weight=model.cloud->size();
    const std::size_t count=std::min<std::size_t>(800,model.cloud->size());
    for (std::size_t i=0;i<count;++i) {
        const auto index=i*model.cloud->size()/count;
        result.points.push_back(model.cloud->points[index].getVector3fMap());
        result.normals.push_back(index<normals.normals.size()?normals.normals[index]:Eigen::Vector3f::Zero());
    }
    return result;
}
struct Comparison {double cost=0;std::vector<ProfileMatch> components;};
Comparison evaluate(const MultiSectionFit& fit,const std::vector<Sample>& samples,
                    const std::vector<std::size_t>& pool,const ProfileMatcher& matcher,double normal_weight) {
    Comparison result;result.components.resize(samples.size());double weight=0;
    const auto inverse=fit.section.frame.inverse();
    for (auto id:pool) {
        SectionModel section;section.camera_origins_2d=fit.section.camera_origins_2d;
        double axial_error=0;
        for (std::size_t i=0;i<samples[id].points.size();++i) {
            section.points_2d.push_back((inverse*samples[id].points[i]).head<2>());
            const Eigen::Vector3f normal=inverse.linear()*samples[id].normals[i];
            section.normals_2d.push_back(normal.head<2>());
            axial_error+=normal.z()*normal.z();
        }
        auto value=matcher.evaluate(section,fit.matches.front().profile,fit.matches.front().transform);
        // An end face must not become a fictitious side face after projection.
        const double cost2=value.fit_cost*value.fit_cost+
            normal_weight*normal_weight*axial_error/std::max<std::size_t>(1,section.points_2d.size());
        result.cost+=samples[id].weight*cost2;weight+=samples[id].weight;
        result.components[id]=std::move(value);
    }
    result.cost=std::sqrt(result.cost/std::max(1.0,weight));return result;
}
std::string rejection(const MultiSectionFit& fit,const Comparison& trial,const Comparison& original,
                      const ProfileClusterProposal& proposal,const ProfileClusteringConfig& config) {
    if (profileConnectionRadius(fit.matches.front().profile,config.connection_scale)+1e-6<proposal.max_gap_m)
        return "winning_profile_radius_too_small";
    if (trial.components[0].rms_dist>std::max(double(original.components[0].rms_dist),config.seed_rms_allowance_m))
        return "original_cluster_fit_degraded";
    for (auto id:proposal.components) if (id) {
        const auto& added=trial.components[id];const auto& previous=original.components[id];
        // A partially observed surface may still be a clear improvement. The
        // final inspection target is not a hard cluster-connection threshold.
        const bool improved=added.inlier_fraction>previous.inlier_fraction+1e-6f &&
                            added.fit_cost+1e-7f<previous.fit_cost;
        if (added.inlier_fraction<config.minimum_added_support && !improved)
            return "added_component_"+std::to_string(id)+"_neither_supported_nor_improved";
    }
    if (!(trial.cost+1e-7<original.cost)) return "no_common_cloud_improvement";
    return "eligible";
}
}

std::optional<ClusteredProfileFit> fitProfileClusters(
    const PointCloud::ConstPtr& cloud,float voxel_m,const std::vector<Eigen::Vector3f>& cameras,
    const std::vector<ProfileModel>& profiles,const ProfileMatcher& matcher,const MultiSectionConfig& config,
    const ProfileClusteringConfig& clustering,const ProfileSearchProgress& progress,const ClusterComparisonLog& log) {
    if (!std::isfinite(clustering.connection_scale) || clustering.connection_scale<0 ||
        !std::isfinite(clustering.minimum_added_support) || clustering.minimum_added_support<=0 ||
        clustering.minimum_added_support>1 || !std::isfinite(clustering.seed_rms_allowance_m) ||
        clustering.seed_rms_allowance_m<=0 || !std::isfinite(clustering.normal_weight_m) || clustering.normal_weight_m<0)
        throw std::invalid_argument("Invalid profile clustering configuration");
    WorkpieceExtractor extractor;
    auto clusters=extractor.extractClusters(cloud,voxel_m);
    if (clusters.empty()) return std::nullopt;
    ClusteredProfileFit result;result.original_cloud=clusters.front().cloud;
    const auto emit=[&](const std::string& text){result.comparison+=text+'\n';if (log) log(text);};
    emit("phase=original components="+std::to_string(clusters.size())+" original_points="+
         std::to_string(clusters.front().cloud->size())+" connection_scale="+std::to_string(clustering.connection_scale));
    auto baseline=fitProfileSections(clusters.front(),cameras,profiles,matcher,config,progress);
    if (!baseline) return std::nullopt;
    result.fit=std::move(*baseline);
    const auto proposals=clustering.enabled?profileClusterProposals(clusters,profiles,clustering.connection_scale):
        std::vector<ProfileClusterProposal>{};
    if (proposals.empty()) {emit("selected=original reason=no_profile_sized_union");return result;}
    std::vector<std::size_t> pool{0};
    for (const auto& proposal:proposals) for (auto id:proposal.components)
        if (std::find(pool.begin(),pool.end(),id)==pool.end()) pool.push_back(id);
    std::vector<Sample> samples(clusters.size());
    for (auto id:pool) samples[id]=sample(clusters[id]);
    const auto original=evaluate(result.fit,samples,pool,matcher,clustering.normal_weight_m);
    std::vector<std::pair<double,std::size_t>> shortlisted;
    // Screen distinct unions cheaply. Only finalists receive the full section
    // search; identical unions from different profile sizes are evaluated once.
    auto coarse=config;
    coarse.max_points_per_section=config.coarse_points_per_section>0?config.coarse_points_per_section:
        std::min(48,config.max_points_per_section);
    coarse.max_points_per_section=std::max(coarse.max_points_per_section,config.min_points_per_section);
    coarse.coarse_points_per_section=0;
    const auto build=[&](const ProfileClusterProposal& proposal){
        auto joined=std::make_shared<PointCloud>();
        for (auto id:proposal.components) *joined+=*clusters[id].cloud;
        return extractor.modelFromCloud(joined);
    };
    const auto report=[&](std::size_t id,const char* phase,const MultiSectionFit& fit,const Comparison& trial,
                          const std::string& decision){
        std::ostringstream out;out<<"proposal="<<id<<" phase="<<phase<<" components=[";
        for (auto component:proposals[id].components) out<<component<<',';
        out<<"] radius_mm="<<1000*proposals[id].radius_m<<" max_gap_mm="<<1000*proposals[id].max_gap_m
           <<" profile="<<fit.matches.front().profile.name<<" original_profile="<<result.fit.matches.front().profile.name
           <<" winner_radius_mm="<<1000*profileConnectionRadius(fit.matches.front().profile,clustering.connection_scale)
           <<" section_rms_mm="<<1000*fit.matches.front().rms_dist
           <<" common_cost_mm="<<1000*original.cost<<"->"<<1000*trial.cost
           <<" original_cluster_rms_mm="<<1000*original.components[0].rms_dist<<"->"<<1000*trial.components[0].rms_dist;
        for (auto component:proposals[id].components) out<<" support_"<<component<<'='
            <<original.components[component].inlier_fraction<<"->"<<trial.components[component].inlier_fraction;
        out<<" decision="<<decision;emit(out.str());
    };
    for (std::size_t i=0;i<proposals.size();++i) {
        std::vector<ProfileModel> eligible;
        for (const auto& profile:profiles)
            if (profileConnectionRadius(profile,clustering.connection_scale)+1e-6>=proposals[i].max_gap_m)
                eligible.push_back(profile);
        emit("phase=union_coarse_start proposal="+std::to_string(i)+"/"+std::to_string(proposals.size())+
             " eligible_profiles="+std::to_string(eligible.size()));
        auto model=build(proposals[i]);
        auto fit=model?fitProfileSections(*model,cameras,eligible,matcher,coarse):std::nullopt;
        if (!fit) {emit("proposal="+std::to_string(i)+" decision=no_usable_section");continue;}
        const auto trial=evaluate(*fit,samples,pool,matcher,clustering.normal_weight_m);
        const auto reason=rejection(*fit,trial,original,proposals[i],clustering);
        report(i,"coarse",*fit,trial,reason);
        if (reason=="eligible") shortlisted.emplace_back(trial.cost,i);
    }
    std::sort(shortlisted.begin(),shortlisted.end());
    for (const auto& item:shortlisted) {
        auto model=build(proposals[item.second]);
        auto fit=fitProfileSections(*model,cameras,profiles,matcher,config,progress);
        if (!fit) continue;
        const auto trial=evaluate(*fit,samples,pool,matcher,clustering.normal_weight_m);
        const auto reason=rejection(*fit,trial,original,proposals[item.second],clustering);
        report(item.second,"full",*fit,trial,reason);
        if (reason!="eligible") continue;
        result.fit=std::move(*fit);result.selected_components=proposals[item.second].components.size();
        emit("selected=union proposal="+std::to_string(item.second)+" reason=explains_added_surfaces_and_preserves_original");
        return result;
    }
    emit("selected=original reason=no_supported_improving_union");return result;
}
} // namespace hb_perception
