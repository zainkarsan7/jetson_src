#include "hb_robot_perception/profile_library.hpp"
#include <algorithm>
#include <set>
#include <stdexcept>

namespace hb_perception{


    ProfileModel ProfileLibrary::makeIPN(
                const std::string& name,
                float h,
                float b,
                float tw,
                float tf,
                float slope
             ){

                ProfileModel profile;
                profile.name = name;
                profile.height = h;
                profile.width = b;

                const float x_outer = 0.5f * b;
                const float x_web = 0.5f * tw;

                const float y_top = 0.5f * h;
                const float y_bottom = -y_top;

                const float half_flange_run = std::max(0.0f,x_outer-x_web);
                const float flange_rise = slope * half_flange_run;

                const float y_top_inner = y_top - tf;
                const float y_top_web = y_top_inner - flange_rise;

                const float y_bot_inner = y_bottom + tf;
                const float y_bot_web = y_bot_inner + flange_rise;


                auto addLine = [&profile](
                    
                    float x1, float x2, float y1, float y2
                ){


                    LineSegment2D seg;
                    seg.a = Eigen::Vector2f(x1,y1);
                    seg.b = Eigen::Vector2f(x2,y2);
                    profile.boundary.emplace_back(seg);

                    

                };

                /**
                 * order clockwise top around profile
                 */
                //top flange
                addLine(-x_outer,x_outer,y_top,y_top);
                ProfileCutFeature top_flange;
                top_flange.name="top_flange";
                top_flange.type = ProfileCutFeatureType::Flange;
                top_flange.start = Eigen::Vector2f(-x_outer,y_top);
                top_flange.end = Eigen::Vector2f(x_outer,y_top);
                top_flange.outward_normal = Eigen::Vector2f::UnitY();
                profile.cut_features.push_back(top_flange);

                addLine(x_outer,x_outer,y_top,y_top_inner);
                addLine(x_outer,x_web,y_top_inner,y_top_web);

                //right web
                addLine(x_web,x_web,y_top_web,y_bot_web);

                ProfileCutFeature right_web;
                right_web.name="right_web";
                right_web.type = ProfileCutFeatureType::Web;
                right_web.start = Eigen::Vector2f(x_web,y_top_web);
                right_web.end = Eigen::Vector2f(x_web,y_bot_web);
                right_web.outward_normal = Eigen::Vector2f::UnitX();
                profile.cut_features.push_back(right_web);

                addLine(x_web,x_outer,y_bot_web,y_bot_inner);
                addLine(x_outer,x_outer,y_bot_inner,y_bottom);

                //bottom flange
                addLine(x_outer,-x_outer,y_bottom,y_bottom);
                ProfileCutFeature bottom_flange;
                bottom_flange.name="bottom_flange";
                bottom_flange.type = ProfileCutFeatureType::Flange;
                bottom_flange.start = Eigen::Vector2f(x_outer,y_bottom);
                bottom_flange.end = Eigen::Vector2f(-x_outer,y_bottom);
                bottom_flange.outward_normal = -Eigen::Vector2f::UnitY();
                profile.cut_features.push_back(bottom_flange);


                addLine(-x_outer,-x_outer,y_bottom,y_bot_inner);
                addLine(-x_outer,-x_web,y_bot_inner,y_bot_web);

                // left web
                addLine(-x_web,-x_web,y_bot_web,y_top_web);
                ProfileCutFeature left_web;
                left_web.name="left_web";
                left_web.type = ProfileCutFeatureType::Web;
                left_web.start = Eigen::Vector2f(-x_web,y_top_web);
                left_web.end = Eigen::Vector2f(-x_web,y_bot_web);
                left_web.outward_normal = -Eigen::Vector2f::UnitX();
                profile.cut_features.push_back(left_web);


                addLine(-x_web,-x_outer,y_top_web,y_top_inner);
                addLine(-x_outer,-x_outer,y_top_inner,y_top);

                return profile;
             }

    std::vector<ProfileModel> ProfileLibrary::flangedProfiles() {
        // Nominal h,b,tw,tf in mm: ArcelorMittal Sections and Merchant Bars,
        // tables IPE / HE / IPN (PDF pages 57,59,65,67,99).
        // https://sections.arcelormittal.com/repository2/Sections/Sections_MB_ArcelorMittal_FR_EN_DE_V2026-1.pdf
        // Retain the existing 12-line sharp-corner representation and IPN taper
        // convention; these are matching approximations, not detailed mill CAD.
        struct Dimensions { const char* name; float h, b, tw, tf, slope; };
        static const Dimensions dimensions[] = {
            {"IPN_120", 120.0f, 58.0f, 5.1f, 7.7f, 0.14f},
            {"IPN_140", 140.0f, 66.0f, 5.7f, 8.6f, 0.14f},
            {"IPN_160", 160.0f, 74.0f, 6.3f, 9.5f, 0.14f},
            {"IPN_180", 180.0f, 82.0f, 6.9f, 10.4f, 0.14f},
            {"IPN_200", 200.0f, 90.0f, 7.5f, 11.3f, 0.14f},
            {"IPN_240", 240.0f, 106.0f, 8.7f, 13.1f, 0.14f},
            {"IPN_300", 300.0f, 125.0f, 10.8f, 16.2f, 0.14f},
            {"IPE_120", 120.0f, 64.0f, 4.4f, 6.3f, 0.0f},
            {"IPE_140", 140.0f, 73.0f, 4.7f, 6.9f, 0.0f},
            {"IPE_160", 160.0f, 82.0f, 5.0f, 7.4f, 0.0f},
            {"IPE_180", 180.0f, 91.0f, 5.3f, 8.0f, 0.0f},
            {"IPE_200", 200.0f, 100.0f, 5.6f, 8.5f, 0.0f},
            {"IPE_240", 240.0f, 120.0f, 6.2f, 9.8f, 0.0f},
            {"IPE_300", 300.0f, 150.0f, 7.1f, 10.7f, 0.0f},
            {"IPE_600", 600.0f, 220.0f, 12.0f, 19.0f, 0.0f},
            {"HEA_120", 114.0f, 120.0f, 5.0f, 8.0f, 0.0f},
            {"HEA_140", 133.0f, 140.0f, 5.5f, 8.5f, 0.0f},
            {"HEA_160", 152.0f, 160.0f, 6.0f, 9.0f, 0.0f},
            {"HEA_180", 171.0f, 180.0f, 6.0f, 9.5f, 0.0f},
            {"HEA_200", 190.0f, 200.0f, 6.5f, 10.0f, 0.0f},
            {"HEA_240", 230.0f, 240.0f, 7.5f, 12.0f, 0.0f},
            {"HEA_300", 290.0f, 300.0f, 8.5f, 14.0f, 0.0f},
            {"HEB_120", 120.0f, 120.0f, 6.5f, 11.0f, 0.0f},
            {"HEB_140", 140.0f, 140.0f, 7.0f, 12.0f, 0.0f},
            {"HEB_160", 160.0f, 160.0f, 8.0f, 13.0f, 0.0f},
            {"HEB_180", 180.0f, 180.0f, 8.5f, 14.0f, 0.0f},
            {"HEB_200", 200.0f, 200.0f, 9.0f, 15.0f, 0.0f},
            {"HEB_240", 240.0f, 240.0f, 10.0f, 17.0f, 0.0f},
            {"HEB_300", 300.0f, 300.0f, 11.0f, 19.0f, 0.0f},
            // Measured specimen, not a standard designation. Parallel flanges;
            // web thickness nominally assumed equal to the 15 mm flanges.
            {"WF_325x300x15", 325.0f, 300.0f, 15.0f, 15.0f, 0.0f},
            {"WF_405x360x15", 405.0f, 360.0f, 15.0f, 15.0f, 0.0f},
        };
        std::vector<ProfileModel> profiles;
        for (const auto& d : dimensions)
            profiles.push_back(makeIPN(d.name, d.h/1000.0f, d.b/1000.0f,
                                       d.tw/1000.0f, d.tf/1000.0f, d.slope));
        return profiles;
    }

    std::vector<ProfileModel> ProfileLibrary::select(
        const std::vector<std::string>& families, const std::vector<std::string>& names,
        const std::string& expected) {
        const std::set<std::string> supported{"IPN", "IPE", "HEA", "HEB", "WF"};
        const std::set<std::string> allowed(families.begin(), families.end());
        if (allowed.empty()) throw std::invalid_argument("profile_families must not be empty");
        for (const auto& family : allowed)
            if (!supported.count(family))
                throw std::invalid_argument("Unknown profile family '"+family+"'; supported: IPN, IPE, HEA, HEB, WF");
        auto profiles = flangedProfiles();
        const auto familyOf = [](const std::string& name) { return name.substr(0, name.find('_')); };
        const auto validate = [&](const std::string& name) {
            if (std::none_of(profiles.begin(), profiles.end(), [&](const auto& p){return p.name==name;}))
                throw std::invalid_argument("Unknown profile name: "+name);
            if (!allowed.count(familyOf(name)))
                throw std::invalid_argument("Profile "+name+" excluded by profile_families");
        };
        const std::set<std::string> selected_names(names.begin(), names.end());
        for (const auto& name : selected_names) validate(name);
        if (!expected.empty()) {
            validate(expected);
            if (!selected_names.empty() && !selected_names.count(expected))
                throw std::invalid_argument("expected_profile "+expected+" excluded by profile_names");
        }
        profiles.erase(std::remove_if(profiles.begin(), profiles.end(), [&](const auto& p) {
            return !allowed.count(familyOf(p.name)) ||
                (!selected_names.empty() && !selected_names.count(p.name)) ||
                (!expected.empty() && p.name!=expected);
        }), profiles.end());
        if (profiles.empty()) throw std::invalid_argument("Profile selection contains no candidates");
        return profiles;
    }

    std::vector<ProfileModel> ProfileLibrary::ipnProfiles() {
        // Preserve the deployed non-experiment shortlist for legacy callers.
        return select({"IPN"}, {"IPN_120", "IPN_160", "IPN_200"});
    }

    std::optional<ProfileModel> ProfileLibrary::find(const std::string& name) {
        const auto profiles = flangedProfiles();
        const auto it = std::find_if(profiles.begin(),profiles.end(),[&name](const auto& p){return p.name==name;});
        if (it==profiles.end()) return std::nullopt;
        return *it;
    }
}
