#pragma once

#include "nantrobot_pathfinding/geometry3d.hpp"

#include <optional>
#include <type_traits>
#include <utility>
#include <vector>

namespace nantrobot {

class Map2D {
public:
    Surface dimension;
    std::vector<Surface> obstacles;

    explicit Map2D(const Surface& dim);

    void add_obstacle(const Surface& obstacle);
    bool remove_obstacle(const Surface& obstacle);
    void remove_volume(const Surface& area);

    void objet_taille(const Fraction& x);
    template <
        typename Scalar,
        typename = std::enable_if_t<!std::is_same_v<std::decay_t<Scalar>, Fraction>>
    >
    void objet_taille(Scalar&& x) {
        const Fraction f = to_fraction(std::forward<Scalar>(x));
        objet_taille(f);
    }

    void map_taille(const Fraction& x);
    template <
        typename Scalar,
        typename = std::enable_if_t<!std::is_same_v<std::decay_t<Scalar>, Fraction>>
    >
    void map_taille(Scalar&& x) {
        const Fraction f = to_fraction(std::forward<Scalar>(x));
        map_taille(f);
    }

    void map_simplify(bool include_boundary = false);
};

class Map3D {
public:
    Volume dimension;
    std::vector<Volume> obstacles;

    explicit Map3D(const Volume& dim);

    void add_obstacle(const Volume& obstacle);
    bool remove_obstacle(const Volume& obstacle);
    void remove_volume(const Volume& volume);

    Map2D transform_map_2d(
        const Vec3& point,
        const Vec3& normale,
        const std::optional<Fraction>& max_height = std::nullopt
    ) const;
};

}  // namespace nantrobot