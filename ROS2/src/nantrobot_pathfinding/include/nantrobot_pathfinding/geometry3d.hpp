#pragma once

#include "nantrobot_pathfinding/fraction.hpp"

#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

namespace nantrobot {

enum class Location {
    INTERIOR,
    BOUNDARY,
    EXTERIOR,
};

struct Vec3 {
    Fraction x;
    Fraction y;
    Fraction z;

    Vec3() : x(0), y(0), z(0) {}
    Vec3(Fraction x_, Fraction y_, Fraction z_)
        : x(std::move(x_)), y(std::move(y_)), z(std::move(z_)) {}

    template <typename X, typename Y, typename Z>
    static Vec3 from(X&& x_, Y&& y_, Z&& z_) {
        return Vec3(
            to_fraction(std::forward<X>(x_)),
            to_fraction(std::forward<Y>(y_)),
            to_fraction(std::forward<Z>(z_))
        );
    }

    static Vec3 zero() { return Vec3(); }

    const Fraction& operator[](int idx) const {
        if (idx == 0) return x;
        if (idx == 1) return y;
        if (idx == 2) return z;
        throw std::out_of_range("Indice Vec3 hors limites (0..2).");
    }

    Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }
    Vec3 operator*(const Fraction& k) const { return Vec3(x * k, y * k, z * k); }

    bool operator==(const Vec3& o) const { return x == o.x && y == o.y && z == o.z; }
    bool operator!=(const Vec3& o) const { return !(*this == o); }
    bool operator<(const Vec3& o) const {
        if (x != o.x) return x < o.x;
        if (y != o.y) return y < o.y;
        return z < o.z;
    }

    Fraction dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }

    Vec3 cross(const Vec3& o) const {
        return Vec3(
            y * o.z - z * o.y,
            z * o.x - x * o.z,
            x * o.y - y * o.x
        );
    }

    bool is_zero() const { return x == 0 && y == 0 && z == 0; }
};

inline Vec3 operator*(const Fraction& k, const Vec3& v) {
    return v * k;
}

using Vec2 = std::pair<Fraction, Fraction>;
using Edge3D = std::pair<Vec3, Vec3>;

class Volume;

class Segment {
public:
    Vec3 a;
    Vec3 b;
    Vec3 direction;
    Vec3 outward_normal;

    Fraction min_x, max_x;
    Fraction min_y, max_y;
    Fraction min_z, max_z;

    Segment(const Vec3& a_, const Vec3& b_, const Vec3& outward_normal_);

    bool contains(const Vec3& p) const;
};

class Surface {
public:
    std::vector<Vec3> vertices;
    Vec3 origin;
    Vec3 normal;
    std::vector<Segment> segments;

    Fraction min_x, max_x;
    Fraction min_y, max_y;
    Fraction min_z, max_z;

    explicit Surface(const std::vector<Vec3>& verts);

    Vec2 project_2d(const Vec3& p) const;
    std::pair<int, int> proj_axes() const { return proj_axes_; }

    Location locate(const Vec3& m) const;
    bool is_in(const Vec3& point, bool include_boundary = true) const;
    Vec3 point_interieur() const;
    bool intersecte_segment(const Segment& seg) const;

    bool est_coplanaire(const Surface& other) const;
    std::vector<Edge3D> segments_orientes_selon(const Vec3& ref_normal) const;
    bool meme_sens_bord(const Vec3& u, const Vec3& v, const Vec3& mid, const Vec3& ref_normal) const;

    std::vector<Edge3D> decouper_segments(
        const std::vector<Edge3D>& segments_a,
        const std::vector<Edge3D>& segments_b
    ) const;

    bool is_intersect(const Surface& other, bool include_boundary = true) const;
    bool is_intersect(const Volume& other, bool include_boundary = true) const;

    std::vector<Surface> intersection(const Surface& other) const;
    std::vector<Surface> unite(const Surface& other) const;

    Surface agrandir(const Fraction& dist) const;

    template <typename Scalar, typename = std::enable_if_t<!std::is_same_v<std::decay_t<Scalar>, Fraction>>>
Surface agrandir(Scalar&& x) const {
    const Fraction f = to_fraction(std::forward<Scalar>(x));
    return agrandir(f);
}
private:
    std::pair<int, int> proj_axes_;
    std::vector<std::pair<Vec2, Vec2>> segments_2d_;

    std::vector<Surface> reconstruire_surfaces(const std::vector<Edge3D>& aretes) const;
};

class Volume {
public:
    std::vector<Surface> surfaces;

    Fraction min_x, max_x;
    Fraction min_y, max_y;
    Fraction min_z, max_z;

    Fraction signed_volume;

    explicit Volume(
        const std::vector<std::vector<Vec3>>& faces,
        bool check_orientation = true
    );

    Location locate(const Vec3& m) const;
    bool is_in(const Vec3& point, bool include_boundary = true) const;

    bool is_intersect(const Volume& other, bool include_boundary = true) const;
    bool is_intersect(const Surface& other, bool include_boundary = true) const;

    std::vector<Volume> intersection(const Volume& other) const;
    std::vector<Volume> unite(const Volume& other) const;

    std::vector<Surface> projection_sur_plan(const Vec3& origine, const Vec3& normale) const;
    std::vector<Surface> projection_sur_surface(const Surface& cible) const;

    Volume agrandir(const Fraction& dist) const;

    template <typename Scalar, typename = std::enable_if_t<!std::is_same_v<std::decay_t<Scalar>, Fraction>>>
    Volume agrandir(Scalar&& x) const {
    const Fraction f = to_fraction(std::forward<Scalar>(x));
    return agrandir(f);
}
    static std::vector<Surface> partitionner_face(const Surface& face, const Volume& decoupeur);

private:
    Fraction compute_signed_volume() const;
    bool aabb_chevauche(const Volume& other, bool strict = false) const;
    bool aabb_chevauche(const Surface& other, bool strict = false) const;
    int orientation_coplanaire(const Surface& sous_face, const Vec3& pt_int) const;

    static std::vector<Edge3D> segments_intersection_plan(
        const Surface& face,
        const Surface& autre_face
    );
    static std::vector<Volume> assembler_volumes(const std::vector<Surface>& faces);
    static Vec3 intersection_trois_plans(
        const Vec3& n1, const Fraction& d1,
        const Vec3& n2, const Fraction& d2,
        const Vec3& n3, const Fraction& d3
    );
};

inline bool is_intersect(const Volume& a, const Volume& b, bool include_boundary = true) {
    return a.is_intersect(b, include_boundary);
}
inline bool is_intersect(const Volume& a, const Surface& b, bool include_boundary = true) {
    return a.is_intersect(b, include_boundary);
}
inline bool is_intersect(const Surface& a, const Volume& b, bool include_boundary = true) {
    return b.is_intersect(a, include_boundary);
}
inline bool is_intersect(const Surface& a, const Surface& b, bool include_boundary = true) {
    return a.is_intersect(b, include_boundary);
}

Volume make_l_prism();
Volume make_box(
    const Fraction& x0, const Fraction& y0, const Fraction& z0,
    const Fraction& x1, const Fraction& y1, const Fraction& z1
);

template <
    typename X0, typename Y0, typename Z0,
    typename X1, typename Y1, typename Z1,
    typename = std::enable_if_t<!(
        std::is_same_v<std::decay_t<X0>, Fraction> &&
        std::is_same_v<std::decay_t<Y0>, Fraction> &&
        std::is_same_v<std::decay_t<Z0>, Fraction> &&
        std::is_same_v<std::decay_t<X1>, Fraction> &&
        std::is_same_v<std::decay_t<Y1>, Fraction> &&
        std::is_same_v<std::decay_t<Z1>, Fraction>
    )>
>
inline Volume make_box(X0&& x0, Y0&& y0, Z0&& z0, X1&& x1, Y1&& y1, Z1&& z1) {
    const Fraction fx0 = to_fraction(std::forward<X0>(x0));
    const Fraction fy0 = to_fraction(std::forward<Y0>(y0));
    const Fraction fz0 = to_fraction(std::forward<Z0>(z0));
    const Fraction fx1 = to_fraction(std::forward<X1>(x1));
    const Fraction fy1 = to_fraction(std::forward<Y1>(y1));
    const Fraction fz1 = to_fraction(std::forward<Z1>(z1));
    return make_box(fx0, fy0, fz0, fx1, fy1, fz1);
}
}  // namespace nantrobot