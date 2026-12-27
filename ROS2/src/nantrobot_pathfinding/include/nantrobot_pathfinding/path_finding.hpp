#pragma once

#include "nantrobot_pathfinding/map.hpp"

#include <optional>
#include <vector>

namespace nantrobot {

/**
 * Compute a path avoiding obstacl in `map` between `a` et `b`
 * (in a Map2D normal to z (0,0,1)). Return std::nullopt if any path exist
 */
std::optional<std::vector<Vec3>> path_find(
    const Map2D& map,
    const Vec3& a,
    const Vec3& b
);

}  // namespace nantrobot