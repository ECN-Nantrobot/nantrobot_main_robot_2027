#include "nantrobot_pathfinding/map.hpp"

#include <stdexcept>

namespace nantrobot {

namespace {

bool meme_surface(const Surface& a, const Surface& b) {
    return a.vertices == b.vertices;
}

bool meme_volume(const Volume& a, const Volume& b) {
    if (a.surfaces.size() != b.surfaces.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.surfaces.size(); ++i) {
        if (!meme_surface(a.surfaces[i], b.surfaces[i])) {
            return false;
        }
    }
    return true;
}

}  // namespace

// ============================================================================
// Map2D
// ============================================================================

Map2D::Map2D(const Surface& dim) : dimension(dim) {}

void Map2D::add_obstacle(const Surface& obstacle) {
    obstacles.push_back(obstacle);
}

bool Map2D::remove_obstacle(const Surface& obstacle) {
    for (auto it = obstacles.begin(); it != obstacles.end(); ++it) {
        if (meme_surface(*it, obstacle)) {
            obstacles.erase(it);
            return true;
        }
    }
    return false;
}

void Map2D::remove_volume(const Surface& area) {
    std::vector<Surface> res;
    for (const auto& obs : obstacles) {
        auto inter = obs.intersection(area);
        res.insert(res.end(), inter.begin(), inter.end());
    }
    obstacles = std::move(res);
}

void Map2D::objet_taille(const Fraction& x) {
    for (auto& obs : obstacles) {
        obs = obs.agrandir(x);
    }
}

void Map2D::map_taille(const Fraction& x) {
    dimension = dimension.agrandir(-x);
}

void Map2D::map_simplify(bool include_boundary) {
    if (obstacles.size() <= 1) {
        return;
    }

    std::vector<Surface> new_l;
    std::vector<Surface> a_traiter = obstacles;

    while (!a_traiter.empty()) {
        Surface courant = std::move(a_traiter.back());
        a_traiter.pop_back();
        bool fusionne = false;

        for (std::size_t idx = 0; idx < new_l.size(); ++idx) {
            if (courant.is_intersect(new_l[idx], include_boundary)) {
                auto fusion = new_l[idx].unite(courant);
                if (fusion.size() == 1) {
                    new_l.erase(new_l.begin() + static_cast<std::ptrdiff_t>(idx));
                    a_traiter.push_back(std::move(fusion[0]));
                    fusionne = true;
                    break;
                }
            }
        }

        if (!fusionne) {
            new_l.push_back(std::move(courant));
        }
    }

    obstacles = std::move(new_l);
}

// ============================================================================
// Map3D
// ============================================================================

Map3D::Map3D(const Volume& dim) : dimension(dim) {}

void Map3D::add_obstacle(const Volume& obstacle) {
    obstacles.push_back(obstacle);
}

bool Map3D::remove_obstacle(const Volume& obstacle) {
    for (auto it = obstacles.begin(); it != obstacles.end(); ++it) {
        if (meme_volume(*it, obstacle)) {
            obstacles.erase(it);
            return true;
        }
    }
    return false;
}

void Map3D::remove_volume(const Volume& volume) {
    std::vector<Volume> res;
    for (const auto& obs : obstacles) {
        auto inter = obs.intersection(volume);
        res.insert(res.end(), inter.begin(), inter.end());
    }
    obstacles = std::move(res);
}

Map2D Map3D::transform_map_2d(
    const Vec3& point,
    const Vec3& normale,
    const std::optional<Fraction>& max_height
) const {
    auto dim_proj = dimension.projection_sur_plan(point, normale);
    if (dim_proj.empty()) {
        throw std::runtime_error("La projection de la dimension 3D est vide.");
    }
    Map2D trs_map_2d(dim_proj[0]);
    for (const auto& obs : obstacles) {
        if (max_height.has_value() && obs.min_z >= *max_height) {
            continue;
        }
        for (const auto& surf : obs.projection_sur_plan(point, normale)) {
            trs_map_2d.add_obstacle(surf);
        }
    }
    return trs_map_2d;
}

}  // namespace nantrobot