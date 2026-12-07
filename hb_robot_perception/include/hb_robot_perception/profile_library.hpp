#pragma once
#include "hb_robot_perception/profile_types.hpp"
#include <vector>
#include <optional>


namespace hb_perception{

    class ProfileLibrary{

        public:

            /**
             * set of ipn profiles
             */
            static std::vector<ProfileModel> ipnProfiles();

            // Extended catalog; the legacy ipnProfiles() shortlist stays unchanged.
            static std::vector<ProfileModel> flangedProfiles();
            // Families: IPN, IPE, HEA, HEB. Empty names means all selected sizes.
            // Invalid/empty selections and conflicting expected_profile fail explicitly.
            static std::vector<ProfileModel> select(
                const std::vector<std::string>& families,
                const std::vector<std::string>& names = {},
                const std::string& expected = "");

            /**
             * function to make ipn profiles
             * h -> height, b -> width, tw -> web thick, tf -> flange thick
             */

             static ProfileModel makeIPN(
                const std::string& name,
                float h,
                float b,
                float tw,
                float tf,
                float slope=0.14f
             );
             static std::optional<ProfileModel> find(const std::string& name);

    };





}
