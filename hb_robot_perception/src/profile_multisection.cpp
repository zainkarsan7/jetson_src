#include "hb_robot_perception/profile_multisection.hpp"
#include <algorithm>
#include <map>
#include <stdexcept>

namespace hb_perception {
namespace {
SectionModel reduce(const SectionModel& input, const MultiSectionConfig& config) {
    struct Cell {Eigen::Vector2f point=Eigen::Vector2f::Zero(),normal=Eigen::Vector2f::Zero();int count=0;};
    std::map<std::pair<int,int>,Cell> cells;
    for (std::size_t i=0;i<input.points_2d.size();++i) {
        const auto& p=input.points_2d[i];
        if (!p.allFinite()) continue;
        auto& cell=cells[{int(std::floor(p.x()/config.voxel_m)),int(std::floor(p.y()/config.voxel_m))}];
        cell.point+=p; ++cell.count;
        if (input.normals_2d.size()==input.points_2d.size()) {
            Eigen::Vector2f normal=input.normals_2d[i];
            if (normal.dot(cell.normal)<0) normal=-normal;
            cell.normal+=normal;
        }
    }
    SectionModel output=input;
    output.points_2d.clear();output.normals_2d.clear();output.point_weights.clear();
    const std::size_t count=std::min(cells.size(),std::size_t(config.max_points_per_section));
    std::size_t index=0,next=0;
    for (const auto& entry:cells) {
        const std::size_t desired=count?next*cells.size()/count:0;
        if (next<count && index==desired) {
            const auto& cell=entry.second;
            output.points_2d.push_back(cell.point/cell.count);
            output.normals_2d.push_back(cell.normal.norm()>0.5f?Eigen::Vector2f(cell.normal.normalized()):Eigen::Vector2f::Zero());
            ++next;
        }
        ++index;
    }
    // Every section has unit total weight, independent of surface density.
    output.point_weights.assign(output.points_2d.size(),output.points_2d.empty()?0.0f:1.0f/output.points_2d.size());
    return output;
}
}

std::optional<MultiSectionFit> fitProfileSections(
    const WorkpieceModel& input, const std::vector<Eigen::Vector3f>& cameras,
    const std::vector<ProfileModel>& profiles, const ProfileMatcher& matcher,
    const MultiSectionConfig& config, const ProfileSearchProgress& progress) {
    if (!input.cloud || input.cloud->empty() || profiles.empty()) return std::nullopt;
    if (config.offsets_m.empty() || config.offsets_m.size()>9 ||
        !std::isfinite(config.voxel_m) || config.voxel_m<=0 ||
        !std::isfinite(config.thickness_m) || config.thickness_m<=0 ||
        config.min_points_per_section<3 || config.max_points_per_section<config.min_points_per_section ||
        config.coarse_points_per_section<0 || config.refine_top_n<0 ||
        (config.coarse_points_per_section>0 &&
         (config.coarse_points_per_section<config.min_points_per_section ||
          config.coarse_points_per_section>config.max_points_per_section)))
        throw std::invalid_argument("Invalid multi-section fitting configuration");
    MultiSectionFit result;
    WorkpieceExtractor extractor;
    const auto normal_axis=extractor.estimateAxisFromNormals(input.cloud,0.025f,&result.axis);
    result.used_normal_axis=result.axis.observable && normal_axis.allFinite() && normal_axis.norm()>0.9f;
    result.workpiece=extractor.withAxis(input,result.used_normal_axis?normal_axis:input.l_axes);
    result.workpiece.surface_normals=result.axis.normals;
    std::vector<SectionModel> slices;
    std::vector<double> offsets;
    for (double offset:config.offsets_m) {
        if (!std::isfinite(offset)) throw std::invalid_argument("Non-finite section offset");
        auto section=extractor.extractSection(result.workpiece,config.center_offset_m+offset,config.thickness_m);
        if (!section || section->points_2d.size()<std::size_t(config.min_points_per_section)) continue;
        auto reduced=reduce(*section,config);
        if (reduced.points_2d.size()<std::size_t(config.min_points_per_section)) continue;
        slices.push_back(std::move(reduced));offsets.push_back(offset);
    }
    if (slices.empty()) return std::nullopt;
    // All slice frames share X/Y axes; their origins differ only along the
    // extrusion axis. Fit a single transform, at the original cut-plane origin.
    result.section=slices.front();
    result.section.origin=result.workpiece.centroid+float(config.center_offset_m)*result.workpiece.l_axes;
    result.section.frame.translation()=result.section.origin;
    result.section.longitudinal_position=config.center_offset_m;
    result.section.points_2d.clear(); result.section.normals_2d.clear();result.section.point_weights.clear();
    result.section.cloud=std::make_shared<PointCloud>();
    const auto inverse=result.section.frame.inverse();
    for (const auto& camera:cameras) {
        if (!camera.allFinite()) continue;
        const Eigen::Vector2f xy=(inverse*camera).head<2>();
        if (std::none_of(result.section.camera_origins_2d.begin(),result.section.camera_origins_2d.end(),
            [&](const auto& previous){return (previous-xy).norm()<0.02f;}))
            result.section.camera_origins_2d.push_back(xy);
    }
    SectionModel coarse=result.section;
    auto coarse_config=config;
    coarse_config.max_points_per_section=config.coarse_points_per_section;
    for (auto& slice:slices) {
        slice.camera_origins_2d=result.section.camera_origins_2d;
        result.section.points_2d.insert(result.section.points_2d.end(),slice.points_2d.begin(),slice.points_2d.end());
        result.section.normals_2d.insert(result.section.normals_2d.end(),slice.normals_2d.begin(),slice.normals_2d.end());
        result.section.point_weights.insert(result.section.point_weights.end(),slice.point_weights.begin(),slice.point_weights.end());
        *result.section.cloud+=*slice.cloud;
        if (config.coarse_points_per_section>0) {
            // Sample each slice separately: retain equal section weights and
            // keep point/normal indices paired, including sparsely seen faces.
            const auto reduced=reduce(slice,coarse_config);
            coarse.points_2d.insert(coarse.points_2d.end(),reduced.points_2d.begin(),reduced.points_2d.end());
            coarse.normals_2d.insert(coarse.normals_2d.end(),reduced.normals_2d.begin(),reduced.normals_2d.end());
            coarse.point_weights.insert(coarse.point_weights.end(),reduced.point_weights.begin(),reduced.point_weights.end());
        }
    }
    if (config.coarse_points_per_section>0) {
        auto search=searchProfiles(result.section,coarse,profiles,matcher,config.refine_top_n,progress);
        result.matches=std::move(search.matches);
        result.candidate_evaluations=std::move(search.candidates);
        result.coarse_points=coarse.points_2d.size();
    } else {
        result.matches=matcher.match(result.section,profiles);
        result.coarse_points=result.section.points_2d.size();
        for (std::size_t i=0;i<result.matches.size();++i) {
            ProfileCandidateEvaluation candidate;
            candidate.coarse=candidate.full=result.matches[i];
            candidate.refined=true;candidate.coarse_rank=candidate.full_rank=i+1;
            result.candidate_evaluations.push_back(std::move(candidate));
        }
    }
    if (result.matches.empty() || !std::isfinite(result.matches.front().fit_cost)) return std::nullopt;
    const auto& common=result.matches.front();
    for (std::size_t i=0;i<slices.size();++i) {
        const auto fit=matcher.refineMatch(slices[i],common);
        const auto fixed=matcher.evaluate(slices[i],common.profile,common.transform);
        const Eigen::Matrix2f rotation=fit.transform.linear()*common.transform.linear().transpose();
        SectionAgreement agreement;
        agreement.offset_m=offsets[i];agreement.points=slices[i].points_2d.size();agreement.rms_m=fixed.rms_dist;
        agreement.translation_m=(fit.transform.translation()-common.transform.translation()).norm();
        agreement.rotation_rad=std::abs(std::atan2(rotation(1,0),rotation(0,0)));
        result.max_translation_m=std::max(result.max_translation_m,agreement.translation_m);
        result.max_rotation_rad=std::max(result.max_rotation_rad,agreement.rotation_rad);
        result.sections.push_back(agreement);
    }
    result.agreement_target_met=int(result.sections.size())>=config.target_sections &&
        result.max_translation_m<=config.agreement_translation_m && result.max_rotation_rad<=config.agreement_rotation_rad;
    result.surfaces=matcher.surfaceErrors(result.section,common);
    return result;
}
} // namespace hb_perception
