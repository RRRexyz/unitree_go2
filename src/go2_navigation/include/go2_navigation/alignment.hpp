#ifndef GO2_NAVIGATION_ALIGNMENT_HPP_
#define GO2_NAVIGATION_ALIGNMENT_HPP_

#include "go2_navigation/navigation_geometry.hpp"
#include <filesystem>
#include <string>

namespace go2_navigation {

struct MapAlignment {
    Transform map_nav_map = Transform::Identity();
    double resolution_m = 0.0;
    std::string map_version;
};

MapAlignment load_alignment(const std::filesystem::path& alignment_file,
                            const std::filesystem::path& expected_prior_map);

}  // namespace go2_navigation
#endif
