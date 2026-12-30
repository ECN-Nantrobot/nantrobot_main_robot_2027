#include "nantrobot_pathfinding/geometry3d.hpp"
#include "nantrobot_pathfinding/map.hpp"
#include "nantrobot_pathfinding/path_finding.hpp"
#include "nantrobot_pathfinding/path_finding_diff.hpp"
#include "nantrobot_pathfinding/path_finding_dubins.hpp"
#include "nantrobot_pathfinding/path_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace nantrobot;

#define CHECK(cond, msg)                                                           \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::ostringstream oss;                                                \
            oss << "Echec test (" << __FILE__ << ":" << __LINE__ << "): " << msg;  \
            throw std::runtime_error(oss.str());                                   \
        }                                                                          \
    } while (0)

namespace {

template <typename X0, typename Y0, typename X1, typename Y1, typename Z = int>
Surface rect_z(X0&& x0, Y0&& y0, X1&& x1, Y1&& y1, Z&& z = 0) {
    Fraction fx0 = to_fraction(std::forward<X0>(x0));
    Fraction fy0 = to_fraction(std::forward<Y0>(y0));
    Fraction fx1 = to_fraction(std::forward<X1>(x1));
    Fraction fy1 = to_fraction(std::forward<Y1>(y1));
    Fraction fz = to_fraction(std::forward<Z>(z));
    return Surface({
        Vec3(fx0, fy0, fz),
        Vec3(fx1, fy0, fz),
        Vec3(fx1, fy1, fz),
        Vec3(fx0, fy1, fz),
    });
}

std::vector<Edge3D> edges_of(const Surface& s) {
    std::vector<Edge3D> res;
    res.reserve(s.segments.size());
    for (const auto& seg : s.segments) {
        res.emplace_back(seg.a, seg.b);
    }
    return res;
}

double path_length_2d(const std::vector<Vec3>& path) {
    double total = 0.0;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        total += std::hypot(
            to_double(path[i + 1].x - path[i].x),
            to_double(path[i + 1].y - path[i].y)
        );
    }
    return total;
}

bool approx_eq(double a, double b, double tol = 1e-6) {
    return std::abs(a - b) <= tol;
}

void verifier_chemin(
    const Map2D& carte,
    const Vec3& a,
    const Vec3& b,
    const std::optional<std::vector<Vec3>>& chemin
) {
    CHECK(chemin.has_value() && !chemin->empty(), "Chemin attendu, recu nullopt ou vide.");
    CHECK(chemin->front() == a, "Depart invalide.");
    CHECK(chemin->back() == b, "Arrivee invalide.");

    const Surface& dim = carte.dimension;
    const auto dim_edges = edges_of(dim);

    for (std::size_t i = 0; i + 1 < chemin->size(); ++i) {
        const Vec3& p = (*chemin)[i];
        const Vec3& q = (*chemin)[i + 1];
        CHECK(p != q, "Deux points consecutifs identiques dans le chemin.");

        for (const auto& [u, v] : dim.decouper_segments({{p, q}}, dim_edges)) {
            Vec3 mid = (u + v) * Fraction(1, 2);
            CHECK(dim.locate(mid) != Location::EXTERIOR, "Un segment sort de la carte.");
        }

        for (const auto& obs : carte.obstacles) {
            for (const auto& [u, v] : obs.decouper_segments({{p, q}}, edges_of(obs))) {
                Vec3 mid = (u + v) * Fraction(1, 2);
                Location loc = obs.locate(mid);
                CHECK(loc != Location::INTERIOR, "Un segment traverse l'interieur d'un obstacle.");
                CHECK(
                    !(loc == Location::BOUNDARY && dim.locate(mid) == Location::BOUNDARY),
                    "Un segment se faufile entre un obstacle et le bord de la carte."
                );
            }
        }
    }
}

void verifier_dubins_path(const Map2D& carte, const std::optional<DubinsPath>& dp) {
    CHECK(dp.has_value(), "Trajectoire Dubins attendue, recu nullopt.");
    const CollisionChecker2D checker(carte);
    CHECK(
        checker.curve_valid(dp->start, dp->segments, dp->turning_radius, 0.02),
        "La trajectoire Dubins traverse un obstacle ou sort de la carte."
    );
    Pose2D cur = dp->start;
    for (const auto& seg : dp->segments) {
        const double r_seg = seg.radius.has_value() ? *seg.radius : dp->turning_radius;
        cur = advance_dubins_pose(cur, seg.kind, seg.length, r_seg);
    }
    CHECK(std::hypot(cur.x - dp->goal.x, cur.y - dp->goal.y) <= 1e-4, "Ecart position fin Dubins.");
    CHECK(std::abs(angle_diff(cur.theta, dp->goal.theta)) <= 1e-3, "Ecart cap fin Dubins.");

    const auto pts = dp->to_vec3_list(0.05, carte.dimension.origin.z);
    verifier_chemin(
        carte,
        dp->start.to_vec3(carte.dimension.origin.z),
        dp->goal.to_vec3(carte.dimension.origin.z),
        pts
    );
}

void verifier_diff_path(
    const Map2D& carte,
    const std::optional<DiffDrivePath>& dp,
    double v_max = 0.3,
    double a_max = 0.5,
    double omega_max = 3.0,
    double alpha_max = 2.0
) {
    CHECK(dp.has_value(), "Trajectoire differentielle attendue, recu nullopt.");
    Pose2D cur = dp->start;
    for (const auto& seg : dp->segments) {
        if (seg.kind == 'P') {
            cur = advance_diff_pose(cur, 'P', seg.angle);
        } else {
            cur = advance_diff_pose(cur, seg.kind, seg.length, seg.radius, seg.direction);
        }
    }
    CHECK(std::hypot(cur.x - dp->goal.x, cur.y - dp->goal.y) <= 1e-4, "Ecart position fin Diff.");
    CHECK(std::abs(angle_diff(cur.theta, dp->goal.theta)) <= 1e-3, "Ecart cap fin Diff.");

    const auto pts = dp->to_vec3_list(0.04, carte.dimension.origin.z);
    verifier_chemin(
        carte,
        dp->start.to_vec3(carte.dimension.origin.z),
        dp->goal.to_vec3(carte.dimension.origin.z),
        pts
    );

    const DiffDriveTimeProfile prof(*dp, v_max, a_max, omega_max, alpha_max);
    if (prof.total_duration() > 0.0) {
        for (int k = 1; k < 25; ++k) {
            const auto sample = prof.evaluate(prof.total_duration() * k / 25.0);
            CHECK(std::abs(sample.v_left) <= v_max + 1e-6, "|v_L| depasse v_max.");
            CHECK(std::abs(sample.v_right) <= v_max + 1e-6, "|v_R| depasse v_max.");
            CHECK(std::abs(sample.omega) <= omega_max + 1e-6, "|omega| depasse omega_max.");
        }
    }
}

void test_fraction_parsing() {
    CHECK(to_fraction("0.8") == Fraction(4, 5), "to_fraction('0.8') != 4/5");
    CHECK(to_fraction("-0.8") == Fraction(-4, 5), "to_fraction('-0.8') != -4/5");
    CHECK(to_fraction("0.08") == Fraction(2, 25), "to_fraction('0.08') != 2/25");
    CHECK(to_fraction("0.12") == Fraction(3, 25), "to_fraction('0.12') ne doit pas etre parse en octal");
    CHECK(to_fraction("0.9") == Fraction(9, 10), "to_fraction('0.9') != 9/10");
    CHECK(to_fraction("+1.5") == Fraction(3, 2), "to_fraction('+1.5') != 3/2");
    CHECK(to_fraction("1 / 2") == Fraction(1, 2), "to_fraction('1 / 2') != 1/2");
    CHECK(to_fraction("-3 / 4") == Fraction(-3, 4), "to_fraction('-3 / 4') != -3/4");
    CHECK(to_fraction("1e-2") == Fraction(1, 100), "to_fraction('1e-2') != 1/100");
    CHECK(to_fraction("-2.5E+2") == Fraction(-250), "to_fraction('-2.5E+2') != -250");
    CHECK(to_fraction(".5") == Fraction(1, 2), "to_fraction('.5') != 1/2");
    CHECK(to_fraction("0.00") == Fraction(0), "to_fraction('0.00') != 0");

    bool caught_nan = false;
    try {
        (void)PathPlanner::double_to_fraction_rounded(std::numeric_limits<double>::quiet_NaN());
    } catch (const std::invalid_argument&) {
        caught_nan = true;
    }
    CHECK(caught_nan, "NaN doit lever std::invalid_argument.");

    bool caught_inf = false;
    try {
        (void)PathPlanner::double_to_fraction_rounded(std::numeric_limits<double>::infinity());
    } catch (const std::invalid_argument&) {
        caught_inf = true;
    }
    CHECK(caught_inf, "Inf doit lever std::invalid_argument.");

    std::cout << "[OK] fraction_parsing\n";
}

void test_geometry3d() {
    Vec3 u = Vec3::from(1, "1/2", 0);
    Vec3 v = Vec3::from(0, 1, 0);
    CHECK(u.dot(v) == Fraction(1, 2), "Produit scalaire incorrect.");
    CHECK(u.cross(v) == Vec3::from(0, 0, 1), "Produit vectoriel incorrect.");

    Segment seg(Vec3::from(0, 0, 0), Vec3::from(2, 0, 0), Vec3::from(0, -1, 0));
    CHECK(seg.contains(Vec3::from(1, 0, 0)), "Le point devrait etre sur le segment.");
    CHECK(!seg.contains(Vec3::from(3, 0, 0)), "Le point ne devrait pas etre sur le segment.");

    Surface s1 = rect_z(0, 0, 2, 2);
    Surface s2 = rect_z(1, 0, 3, 2);
    CHECK(s1.locate(Vec3::from(1, 1, 0)) == Location::INTERIOR, "s1 INTERIOR");
    CHECK(s1.locate(Vec3::from(0, 1, 0)) == Location::BOUNDARY, "s1 BOUNDARY");
    CHECK(s1.locate(Vec3::from(5, 5, 0)) == Location::EXTERIOR, "s1 EXTERIOR");

    auto inter_s = s1.intersection(s2);
    CHECK(inter_s.size() == 1 && inter_s[0].locate(Vec3::from("3/2", 1, 0)) == Location::INTERIOR, "Surface::intersection");

    auto union_s = s1.unite(s2);
    CHECK(union_s.size() == 1 && union_s[0].locate(Vec3::from("5/2", 1, 0)) == Location::INTERIOR, "Surface::unite");

    Surface s1_grand = s1.agrandir("1/2");
    CHECK(s1_grand.locate(Vec3::from("-1/4", 1, 0)) == Location::INTERIOR, "Surface::agrandir(+)");
    Surface s1_petit = s1.agrandir("-1/2");
    CHECK(s1_petit.locate(Vec3::from("1/4", 1, 0)) == Location::EXTERIOR, "Surface::agrandir(-)");

    Volume prism = make_l_prism();
    CHECK(prism.signed_volume == Fraction(6), "Volume prisme L != 6");
    CHECK(prism.locate(Vec3::from("1/2", "1/2", 1)) == Location::INTERIOR, "Prisme INTERIOR");
    CHECK(prism.locate(Vec3::from("3/2", "3/2", 1)) == Location::EXTERIOR, "Prisme EXTERIOR");
    CHECK(prism.locate(Vec3::from(1, 1, 1)) == Location::BOUNDARY, "Prisme BOUNDARY");

    Volume creux = make_box(1, 1, 0, 2, 2, 2);
    CHECK(is_intersect(prism, creux, true), "Contact bord attendu");
    CHECK(!is_intersect(prism, creux, false), "Pas de chevauchement strict attendu");
    CHECK(prism.intersection(creux).empty(), "Intersection vide attendue");
    CHECK(prism.unite(creux)[0].signed_volume == Fraction(8), "Union volume != 8");

    auto proj = prism.projection_sur_plan(Vec3::from(0, 0, 0), Vec3::from(0, 0, 1));
    CHECK(proj.size() == 1 && proj[0].locate(Vec3::from("1/2", "3/2", 0)) == Location::INTERIOR, "Projection INTERIOR");
    CHECK(proj[0].locate(Vec3::from("3/2", "3/2", 0)) == Location::EXTERIOR, "Projection EXTERIOR");

    CHECK(prism.agrandir("1/2").signed_volume == Fraction(24), "Volume::agrandir != 24");
    std::cout << "[OK] geometry3d\n";
}

void test_map() {
    Map2D m2d(rect_z(0, 0, 10, 10));
    Surface o1 = rect_z(2, 2, 5, 5);
    Surface o2 = rect_z(4, 2, 7, 5);
    Surface o3 = rect_z(8, 8, 9, 9);
    m2d.add_obstacle(o1);
    m2d.add_obstacle(o2);
    m2d.add_obstacle(o3);
    CHECK(m2d.obstacles.size() == 3, "3 obstacles attendus");

    CHECK(m2d.remove_obstacle(o3), "Suppression o3 echouee");
    CHECK(m2d.obstacles.size() == 2, "2 obstacles attendus");

    m2d.map_simplify(false);
    CHECK(m2d.obstacles.size() == 1, "Fusion o1+o2 attendue");
    CHECK(m2d.obstacles[0].locate(Vec3::from(6, 3, 0)) == Location::INTERIOR, "Point dans obstacle fusionne");

    m2d.objet_taille("1/2");
    CHECK(m2d.obstacles[0].locate(Vec3::from("7/4", 3, 0)) == Location::INTERIOR, "objet_taille");

    m2d.map_taille(1);
    CHECK(m2d.dimension.locate(Vec3::from("1/2", 5, 0)) == Location::EXTERIOR, "map_taille EXTERIOR");
    CHECK(m2d.dimension.locate(Vec3::from(5, 5, 0)) == Location::INTERIOR, "map_taille INTERIOR");

    // Map3D -> Map2D avec degagement vertical max_height
    Map3D m3d(make_box(0, 0, 0, 10, 10, 5));
    Volume b_sol = make_box(3, 3, 0, 5, 5, 4);
    Volume b_aerien = make_box(7, 7, 2, 8, 8, 4);
    m3d.add_obstacle(b_sol);
    m3d.add_obstacle(b_aerien);

    Map2D proj_all = m3d.transform_map_2d(Vec3::from(0, 0, 0), Vec3::from(0, 0, 1));
    CHECK(proj_all.obstacles.size() == 2, "2 obstacles projetes attendus sans max_height");

    Map2D proj_clear = m3d.transform_map_2d(Vec3::from(0, 0, 0), Vec3::from(0, 0, 1), Fraction(1));
    CHECK(proj_clear.obstacles.size() == 1, "1 obstacle attendu avec max_height=1 (portique ignore)");
    CHECK(proj_clear.obstacles[0].locate(Vec3::from(4, 4, 0)) == Location::INTERIOR, "Obstacle au sol projete");

    CHECK(m3d.remove_obstacle(b_aerien), "Suppression b_aerien echouee");
    CHECK(m3d.obstacles.size() == 1, "1 obstacle 3D attendu");

    std::cout << "[OK] map\n";
}

void test_path_finding() {
    Map2D c1(rect_z(0, 0, 10, 10));
    auto ch1 = path_find(c1, Vec3::from(1, 1, 0), Vec3::from(9, 9, 0));
    CHECK(ch1.has_value() && ch1->size() == 2, "Chemin direct attendu");

    auto ch2 = path_find(c1, Vec3::from(2, 2, 0), Vec3::from(2, 2, 0));
    CHECK(ch2.has_value() && ch2->size() == 1 && (*ch2)[0] == Vec3::from(2, 2, 0), "Cas A == B");

    c1.add_obstacle(rect_z(4, 4, 6, 6));
    CHECK(!path_find(c1, Vec3::from(-1, 0, 0), Vec3::from(9, 9, 0)).has_value(), "Depart hors carte");
    CHECK(!path_find(c1, Vec3::from(5, 5, 0), Vec3::from(9, 9, 0)).has_value(), "Depart dans obstacle");

    auto ch4 = path_find(c1, Vec3::from(1, 5, 0), Vec3::from(9, 5, 0));
    verifier_chemin(c1, Vec3::from(1, 5, 0), Vec3::from(9, 5, 0), ch4);
    CHECK(ch4->size() >= 3, "Contournement attendu (>= 3 points)");

    Map2D c2(rect_z(0, 0, 12, 10));
    c2.add_obstacle(rect_z(3, 0, 4, 7));
    c2.add_obstacle(rect_z(7, 3, 8, 10));
    auto ch5 = path_find(c2, Vec3::from(1, 2, 0), Vec3::from(11, 8, 0));
    verifier_chemin(c2, Vec3::from(1, 2, 0), Vec3::from(11, 8, 0), ch5);

    Surface salle_L({
        Vec3::from(0, 0, 0), Vec3::from(10, 0, 0), Vec3::from(10, 4, 0),
        Vec3::from(4, 4, 0), Vec3::from(4, 10, 0), Vec3::from(0, 10, 0),
    });
    Map2D c3(salle_L);
    auto ch6 = path_find(c3, Vec3::from(8, 2, 0), Vec3::from(2, 8, 0));
    verifier_chemin(c3, Vec3::from(8, 2, 0), Vec3::from(2, 8, 0), ch6);
    CHECK(
        std::find(ch6->begin(), ch6->end(), Vec3::from(4, 4, 0)) != ch6->end(),
        "Le chemin en L doit passer par le coin rentrant (4, 4, 0)."
    );

    Map2D c4(rect_z(0, 0, 10, 10));
    c4.add_obstacle(rect_z(4, 0, 6, 10));
    CHECK(!path_find(c4, Vec3::from(1, 5, 0), Vec3::from(9, 5, 0)).has_value(), "Mur infranchissable");

    // Plan vertical YZ issu d'une projection 3D -> 2D
    Map3D monde_yz(make_box(0, 0, 0, 4, 10, 10));
    monde_yz.add_obstacle(make_box(1, 4, 4, 3, 6, 6));
    Map2D carte_yz = monde_yz.transform_map_2d(Vec3::from(0, 0, 0), Vec3::from(1, 0, 0));
    auto ch_yz = path_find(carte_yz, Vec3::from(0, 1, 5), Vec3::from(0, 9, 5));
    verifier_chemin(carte_yz, Vec3::from(0, 1, 5), Vec3::from(0, 9, 5), ch_yz);
    CHECK(ch_yz->size() >= 3, "Contournement YZ attendu (>= 3 points)");

    // Optimalite entre deux contournements
    Map2D c5(rect_z(0, 0, 16, 12));
    c5.add_obstacle(rect_z(6, 3, 8, 7));
    c5.add_obstacle(rect_z(4, 5, 5, 10));
    const Vec3 p_start = Vec3::from(1, 6, 0);
    const Vec3 p_goal = Vec3::from(15, 6, 0);
    auto ch8 = path_find(c5, p_start, p_goal);
    verifier_chemin(c5, p_start, p_goal, ch8);
    const double optimal_len = std::hypot(5.0, 3.0) + 2.0 + std::hypot(7.0, 3.0);
    const double actual_len = path_length_2d(*ch8);
    CHECK(
        approx_eq(actual_len, optimal_len, 1e-6),
        "Chemin non optimal : obtenu " << actual_len << ", attendu " << optimal_len
    );

    std::cout << "[OK] path_finding\n";
}

void test_dubins() {
    // 1. Courbes analytiques de Dubins (6 mots)
    const double R = 1.0;
    const std::vector<std::tuple<Pose2D, Pose2D, std::string>> cas = {
        {{0.0, 0.0, 0.0}, {5.0, 0.0, 0.0}, "LSL aligne"},
        {{0.0, 0.0, 0.4}, {4.0, 3.0, 0.6}, "LSL"},
        {{0.0, 0.0, 2.5}, {4.0, -3.0, -2.2}, "RSR"},
        {{0.0, 0.0, 1.2}, {4.0, 0.5, -1.2}, "LSR"},
        {{0.0, 0.0, -1.2}, {4.0, -0.5, 1.2}, "RSL"},
        {{0.0, 0.0, 0.0}, {0.5, 0.0, kPi}, "RLR/LRL demi-tour"},
        {{0.0, 0.0, kPi / 2.0}, {0.4, 0.2, -kPi / 2.0}, "LRL/RLR"},
    };
    for (const auto& [s, g, label] : cas) {
        const DubinsPath dp = dubins_shortest_path(s, g, R);
        const double euclid = std::hypot(g.x - s.x, g.y - s.y);
        CHECK(dp.length() >= euclid - 1e-9, label << " longueur < euclidienne");
        Pose2D cur = s;
        for (const auto& seg : dp.segments) {
            cur = advance_dubins_pose(cur, seg.kind, seg.length, R);
        }
        CHECK(std::hypot(cur.x - g.x, cur.y - g.y) <= 1e-4, label << " ecart position");
        CHECK(std::abs(angle_diff(cur.theta, g.theta)) <= 1e-3, label << " ecart cap");
    }

    const DubinsPath dp_zero = dubins_shortest_path({1.0, 2.0, 0.5}, {1.0, 2.0, 0.5}, R);
    CHECK(dp_zero.length() == 0.0 && dp_zero.segments.empty(), "Dubins start==goal");

    // 2. Hybrid A* sans obstacle
    Map2D c1(rect_z(0, 0, 10, 10));
    DubinsOptions opts;
    opts.turning_radius = 0.5;
    const auto dp1 = path_find_dubins(c1, Pose2D{1.0, 5.0, 0.0}, Pose2D{9.0, 5.0, 0.0}, opts);
    verifier_dubins_path(c1, dp1);
    CHECK(approx_eq(dp1->length(), 8.0, 1e-5), "Longueur directe Dubins != 8.0");

    // 3. Contournement obstacle unique
    c1.add_obstacle(rect_z(4, 3, 6, 7));
    opts.turning_radius = 0.4;
    const auto dp2 = path_find_dubins(c1, Pose2D{1.0, 5.0, 0.0}, Pose2D{9.0, 5.0, 0.0}, opts);
    verifier_dubins_path(c1, dp2);
    CHECK(dp2->length() > 8.0, "Contournement Dubins doit etre > 8.0");

    // 4. Chicane
    Map2D c2(rect_z(0, 0, 12, 10));
    c2.add_obstacle(rect_z(3, 0, 4, 7));
    c2.add_obstacle(rect_z(7, 3, 8, 10));
    const auto dp3 = path_find_dubins(c2, Pose2D{1.0, 2.0, 0.0}, Pose2D{11.0, 8.0, 0.0}, opts);
    verifier_dubins_path(c2, dp3);

    // 5. Piece en L
    Surface salle_L({
        Vec3::from(0, 0, 0), Vec3::from(10, 0, 0), Vec3::from(10, 4, 0),
        Vec3::from(4, 4, 0), Vec3::from(4, 10, 0), Vec3::from(0, 10, 0),
    });
    Map2D c3(salle_L);
    opts.turning_radius = 0.5;
    const auto dp4 =
        path_find_dubins(c3, Pose2D{8.0, 2.0, kPi}, Pose2D{2.0, 8.0, kPi / 2.0}, opts);
    verifier_dubins_path(c3, dp4);

    // 6. Mur infranchissable et poses invalides
    Map2D c4(rect_z(0, 0, 10, 10));
    c4.add_obstacle(rect_z(4, 0, 6, 10));
    CHECK(!path_find_dubins(c4, Pose2D{1.0, 5.0, 0.0}, Pose2D{9.0, 5.0, 0.0}, opts).has_value(), "Mur Dubins");
    CHECK(!path_find_dubins(c1, Pose2D{-1.0, 5.0, 0.0}, Pose2D{9.0, 5.0, 0.0}, opts).has_value(), "Hors carte Dubins");
    CHECK(!path_find_dubins(c1, Pose2D{5.0, 5.0, 0.0}, Pose2D{9.0, 5.0, 0.0}, opts).has_value(), "Dans obstacle Dubins");

    // 7. Couloir etroit 8 cm
    Map2D c_etroit(rect_z("1/10", "1/10", "29/10", "19/10"));
    c_etroit.add_obstacle(rect_z("9/10", "1/5", "3/2", "7/5"));
    c_etroit.add_obstacle(rect_z("158/100", "1/2", "218/100", "17/10"));
    DubinsOptions opts_etroit;
    opts_etroit.turning_radius = 0.2;
    opts_etroit.start_theta = 0.0;
    const auto dp_etroit_libre =
        path_find_dubins(c_etroit, Vec3::from("9/20", 1, 0), Vec3::from("154/100", 1, 0), opts_etroit);
    verifier_dubins_path(c_etroit, dp_etroit_libre);
    opts_etroit.goal_theta = kPi / 2.0;
    const auto dp_etroit_pose =
        path_find_dubins(c_etroit, Pose2D{0.45, 1.0, 0.0}, Pose2D{1.54, 1.0, kPi / 2.0}, opts_etroit);
    verifier_dubins_path(c_etroit, dp_etroit_pose);

    // 8. Tres faible rayon R = 0.05 + verification DubinsTimeProfile
    Map2D c_couloir(rect_z("1/10", "1/10", "29/10", "19/10"));
    c_couloir.add_obstacle(rect_z("9/10", "3/10", "3/2", "13/10"));
    c_couloir.add_obstacle(rect_z("17/10", "7/10", "23/10", "17/10"));
    DubinsOptions opts_small;
    opts_small.turning_radius = 0.05;
    opts_small.start_theta = 0.0;
    const auto dp_small_r =
        path_find_dubins(c_couloir, Vec3::from("9/20", 1, 0), Vec3::from("5/2", 1, 0), opts_small);
    verifier_dubins_path(c_couloir, dp_small_r);
    CHECK(dp_small_r->segments.size() <= 12, "Trop de segments Dubins (oscillations).");

    const DubinsTimeProfile prof(*dp_small_r, 0.3, 0.5, 3.0, 2.0);
    CHECK(prof.total_duration() > 0.0, "DubinsTimeProfile duration > 0");
    for (int k = 1; k < 20; ++k) {
        const auto s = prof.evaluate(prof.total_duration() * k / 20.0);
        CHECK(std::abs(s.v) <= 0.3 + 1e-6, "Dubins |v| <= v_max");
        CHECK(std::abs(s.omega) <= 3.0 + 1e-6, "Dubins |omega| <= omega_max");
    }

    std::cout << "[OK] path_finding_dubins\n";
}

void test_diff_drive() {
    Map2D c1(rect_z(0, 0, 10, 10));
    DiffDriveOptions opts;
    opts.start_theta = 0.0;

    // 1. Cible derriere -> marche arriere sans pivot
    const auto dp_rev = path_find_diff(c1, Vec3::from(2, 1, 0), Vec3::from("1/2", 1, 0), opts);
    verifier_diff_path(c1, dp_rev);
    for (const auto& s : dp_rev->segments) {
        CHECK(s.direction == -1 && s.kind != 'P', "Marche arriere directe attendue.");
    }

    // 2. Rotation sur place
    const auto dp_piv = path_find_diff(c1, Pose2D{1.0, 1.0, 0.0}, Pose2D{1.0, 1.0, kPi / 2.0}, {});
    verifier_diff_path(c1, dp_piv);
    CHECK(dp_piv->segments.size() == 1 && dp_piv->segments[0].kind == 'P', "Pivot unique attendu.");

    // 3. Contournement avec virage arrondi
    Map2D c_couloir(rect_z("1/10", "1/10", "29/10", "19/10"));
    c_couloir.add_obstacle(rect_z("9/10", "3/10", "3/2", "13/10"));
    c_couloir.add_obstacle(rect_z("17/10", "7/10", "23/10", "17/10"));
    const auto dp_obs = path_find_diff(c_couloir, Vec3::from("9/20", 1, 0), Vec3::from("5/2", 1, 0), opts);
    verifier_diff_path(c_couloir, dp_obs);
    const bool has_arc = std::any_of(dp_obs->segments.begin(), dp_obs->segments.end(), [](const DiffSegment& s) {
        return s.kind == 'L' || s.kind == 'R';
    });
    CHECK(has_arc, "Virage arrondi L/R attendu en mode diff.");

    // 4. Chicane et piece en L
    Map2D c2(rect_z(0, 0, 12, 10));
    c2.add_obstacle(rect_z(3, 0, 4, 7));
    c2.add_obstacle(rect_z(7, 3, 8, 10));
    const auto dp_chic = path_find_diff(c2, Pose2D{1.0, 2.0, 0.0}, Pose2D{11.0, 8.0, 0.0}, {});
    verifier_diff_path(c2, dp_chic);

    Surface salle_L({
        Vec3::from(0, 0, 0), Vec3::from(10, 0, 0), Vec3::from(10, 4, 0),
        Vec3::from(4, 4, 0), Vec3::from(4, 10, 0), Vec3::from(0, 10, 0),
    });
    Map2D c3(salle_L);
    const auto dp_L = path_find_diff(c3, Pose2D{8.0, 2.0, kPi}, Pose2D{2.0, 8.0, kPi / 2.0}, {});
    verifier_diff_path(c3, dp_L);

    // 5. Couloir etroit 8 cm
    Map2D c_etroit(rect_z("1/10", "1/10", "29/10", "19/10"));
    c_etroit.add_obstacle(rect_z("9/10", "1/5", "3/2", "7/5"));
    c_etroit.add_obstacle(rect_z("158/100", "1/2", "218/100", "17/10"));
    const auto dp_gap = path_find_diff(c_etroit, Pose2D{1.54, 1.0, 0.0}, Pose2D{1.54, 1.4, kPi / 2.0}, {});
    verifier_diff_path(c_etroit, dp_gap);

    // 6. Mur infranchissable
    Map2D c4(rect_z(0, 0, 10, 10));
    c4.add_obstacle(rect_z(4, 0, 6, 10));
    CHECK(!path_find_diff(c4, Pose2D{1.0, 5.0, 0.0}, Pose2D{9.0, 5.0, 0.0}, {}).has_value(), "Mur diff");

    std::cout << "[OK] path_finding_diff\n";
}

void test_path_duration() {
    CHECK(PathPlanner::compute_duration({}, 2.0, 1.5) == 0.0, "Duree vide != 0");
    CHECK(PathPlanner::compute_duration({Vec3::from(1, 2, 0)}, 2.0, 1.5) == 0.0, "Duree 1 point != 0");

    const double t_trap = PathPlanner::compute_duration(
        {Vec3::from(0, 0, 0), Vec3::from(6, 0, 0)}, 2.0, 1.5
    );
    CHECK(approx_eq(t_trap, 13.0 / 3.0, 1e-9), "Profil trapezoidal incorrect.");

    const double t_tri = PathPlanner::compute_duration(
        {Vec3::from(0, 0, 0), Vec3::from("3/2", 0, 0)}, 2.0, 1.5
    );
    CHECK(approx_eq(t_tri, 2.0, 1e-9), "Profil triangulaire incorrect.");

    const double t_collinear = PathPlanner::compute_duration(
        {Vec3::from(0, 0, 0), Vec3::from(2, 0, 0), Vec3::from(6, 0, 0)}, 2.0, 1.5
    );
    CHECK(approx_eq(t_collinear, t_trap, 1e-9), "Segments colineaires non fusionnes.");

    const double t_turn_lin = PathPlanner::compute_duration(
        {Vec3::from(0, 0, 0), Vec3::from("3/2", 0, 0), Vec3::from("3/2", "3/2", 0)}, 2.0, 1.5
    );
    CHECK(approx_eq(t_turn_lin, 4.0, 1e-9), "Duree virage 90 degres lineaire incorrecte.");

    // Avec rotation sur place : plus long que lineaire pur
    const double t_turn_rot = PathPlanner::compute_duration(
        {Vec3::from(0, 0, 0), Vec3::from("3/2", 0, 0), Vec3::from("3/2", "3/2", 0)},
        2.0, 1.5, 3.0, 2.0
    );
    CHECK(t_turn_rot > t_turn_lin, "Duree avec rotation sur place doit depasser lineaire pur.");

    std::cout << "[OK] path_duration\n";
}

void test_integration_complete() {
    auto t0 = std::chrono::steady_clock::now();

    Map3D monde(make_box(0, 0, 0, 20, 10, 5));
    monde.add_obstacle(make_box(6, 2, 0, 10, 6, 4));
    monde.add_obstacle(make_box(9, 4, 0, 13, 8, 3));

    Map2D carte = monde.transform_map_2d(Vec3::from(0, 0, 0), Vec3::from(0, 0, 1));
    carte.map_taille("1/2");
    carte.objet_taille("1/2");
    carte.map_simplify(true);

    CHECK(carte.obstacles.size() == 1, "Les deux obstacles doivent avoir fusionne.");
    auto ch = path_find(carte, Vec3::from(2, 5, 0), Vec3::from(18, 5, 0));
    verifier_chemin(carte, Vec3::from(2, 5, 0), Vec3::from(18, 5, 0), ch);

    auto t1 = std::chrono::steady_clock::now();
    auto us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
    std::cout << "[OK] Integration complete (chemin en " << ch->size()
              << " points, " << us << " us)\n";
}

std::filesystem::path trouver_fichier_data(const std::filesystem::path& relatif) {
    if (std::filesystem::exists(relatif)) {
        return relatif;
    }
    const std::filesystem::path parent = std::filesystem::path("..") / relatif;
    if (std::filesystem::exists(parent)) {
        return parent;
    }
    return relatif;
}

void test_path_planner() {
    const std::filesystem::path map_file = trouver_fichier_data("data/map_data.txt");
    const std::filesystem::path robot_file = trouver_fichier_data("data/robot_data.txt");

    PathPlanner planner(map_file, robot_file);

    CHECK(planner.robot_size == Fraction(1, 2), "robot_size attendu = 1/2");
    CHECK(planner.robot_speed == Fraction(2), "robot_speed attendu = 2");
    CHECK(planner.robot_acceleration == Fraction(3, 2), "robot_acceleration attendu = 3/2");
    CHECK(planner.robot_angular_speed == Fraction(3), "robot_angular_speed defaut = 3");
    CHECK(planner.robot_angular_acceleration == Fraction(2), "robot_angular_acceleration defaut = 2");
    CHECK(planner.raw_carte.obstacles.size() == 2, "2 obstacles bruts attendus");
    CHECK(planner.carte.obstacles.size() == 2, "2 obstacles attendus dans la carte");

    CHECK(
        planner.carte.dimension.locate(Vec3::from("1/4", 5, 0)) == Location::EXTERIOR,
        "La carte navigable devrait etre retrecie de robot_size."
    );
    CHECK(
        planner.carte.dimension.locate(Vec3::from(1, 5, 0)) == Location::INTERIOR,
        "Point (1, 5, 0) devrait etre dans la carte navigable."
    );

    const Vec3 pt_inflated = Vec3::from("11/4", 4, 0);
    const bool inflated_hit = std::any_of(
        planner.carte.obstacles.begin(),
        planner.carte.obstacles.end(),
        [&](const Surface& obs) { return obs.locate(pt_inflated) == Location::INTERIOR; }
    );
    CHECK(inflated_hit, "L'obstacle devrait etre gonfle de robot_size.");

    const Vec3 depart = Vec3::from(1, 5, 0);
    const Vec3 arrivee = Vec3::from(9, 5, 0);
    auto chemin = planner.path(depart, arrivee);
    verifier_chemin(planner.carte, depart, arrivee, chemin);
    CHECK(chemin->size() >= 3, "Un contournement (>= 3 points) est attendu.");
    const double duree_chemin = planner.path_duration();
    CHECK(duree_chemin > 0.0, "La duree du chemin doit etre > 0.");

    // Sensibilite a robot_angular_acceleration dans path_duration()
    const Fraction alpha_orig = planner.robot_angular_acceleration;
    planner.robot_angular_acceleration = Fraction(1, 4);
    const double duree_lente = planner.path_duration();
    CHECK(duree_lente > duree_chemin, "Duree avec alpha plus faible doit augmenter.");
    planner.robot_angular_acceleration = alpha_orig;

    // Projection 2D automatique lorsque z != 0
    const auto chemin_z = planner.path(Vec3::from(1, 5, "0.001"), Vec3::from(9, 5, "-0.25"));
    CHECK(chemin_z.has_value() && chemin_z->size() >= 3, "Projection z != 0 attendue dans path().");
    for (const auto& pt : *chemin_z) {
        CHECK(pt.z == 0, "Le waypoint projete doit avoir z == 0.");
    }

    // Verification path_float (incluant 0.8f et z != 0)
    const auto chemin_f1 = planner.path_float({1.0f, 5.0f}, {9.0f, 5.0f});
    CHECK(chemin_f1.size() >= 3, "path_float({1,5}, {9,5}) doit renvoyer un chemin.");
    const auto chemin_f2 = planner.path_float({0.8f, 5.0f}, {9.2f, 5.0f});
    CHECK(chemin_f2.size() >= 3, "path_float({0.8,5}, {9.2,5}) doit fonctionner sans erreur.");
    const auto chemin_f3 = planner.path_float({1.0f, 5.0f, 0.15f}, {9.0f, 5.0f, -0.3f});
    CHECK(chemin_f3.size() >= 3, "path_float avec z != 0 doit projeter sur le plan 2D.");
    for (const auto& pt : chemin_f3) {
        CHECK(pt.size() == 3 && pt[2] == 0.0f, "path_float projete doit avoir z == 0.");
    }

    // Test plan() / plan_duration() pour graph, dubins, diff (cap d'arrivee libre)
    const auto p_dub = planner.plan(depart, arrivee, PlannerMode::DUBINS, 0.0, std::nullopt);
    CHECK(p_dub.has_value() && p_dub->size() >= 2, "plan(DUBINS) attendu.");
    CHECK(planner.plan_duration(PlannerMode::DUBINS) > 0.0, "plan_duration(DUBINS) > 0.");

    const auto p_diff = planner.plan(depart, arrivee, PlannerMode::DIFF, 0.0);
    CHECK(p_diff.has_value() && p_diff->size() >= 2, "plan(DIFF) attendu.");
    CHECK(planner.plan_duration(PlannerMode::DIFF) > 0.0, "plan_duration(DIFF) > 0.");

    // Format carte Python (un polygone par ligne, ';', commentaires '#') + robot_data avec '#'
    const std::filesystem::path tmp_map = std::filesystem::temp_directory_path() / "nantrobot_py_map.txt";
    const std::filesystem::path tmp_rob = std::filesystem::temp_directory_path() / "nantrobot_py_robot.txt";
    {
        std::ofstream mf(tmp_map);
        mf << "# Contour\n"
           << "0,0,0; 3,0,0; 3,2,0; 0,2,0 # inline\n"
           << "1,1/2; 3/2,1/2; 3/2,1; 1,1\n";
        std::ofstream rf(tmp_rob);
        rf << "# Params robot\n"
           << "robot_size = 1/10 # 10 cm\n"
           << "robot_speed = 3/10\n"
           << "robot_acceleration = 1/2\n"
           << "robot_angular_speed = 3\n"
           << "robot_angular_acceleration = 2\n";
    }
    try {
        PathPlanner py_planner(tmp_map, tmp_rob);
        CHECK(py_planner.raw_carte.obstacles.size() == 1, "Format Python : 1 obstacle attendu.");
        CHECK(py_planner.robot_size == Fraction(1, 10), "robot_size inline comment");
        CHECK(py_planner.plan(Vec3::from("1/2", "3/4", 0), Vec3::from("5/2", "3/4", 0), PlannerMode::DIFF).has_value(),
              "Plan diff sur carte format Python");
    } catch (...) {
        std::filesystem::remove(tmp_map);
        std::filesystem::remove(tmp_rob);
        throw;
    }
    std::filesystem::remove(tmp_map);
    std::filesystem::remove(tmp_rob);

    std::cout << "[OK] path_planner (" << chemin->size() << " points, duree "
              << duree_chemin << " s)\n";
}

#ifdef NANTROBOT_ENABLE_ROS2
void test_ros2_path_msg() {
    const std::filesystem::path map_file = trouver_fichier_data("data/map_data.txt");
    const std::filesystem::path robot_file = trouver_fichier_data("data/robot_data.txt");
    PathPlanner planner(map_file, robot_file);

    geometry_msgs::msg::PoseStamped start;
    start.header.frame_id = "map";
    start.pose.position.x = 1.0;
    start.pose.position.y = 5.0;
    start.pose.position.z = 0.0;
    start.pose.orientation.w = 1.0;

    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = 9.0;
    goal.pose.position.y = 5.0;
    goal.pose.position.z = 0.0;
    goal.pose.orientation.w = 1.0;

    const nav_msgs::msg::Path msg = planner.path_msg(start, goal, "map");
    CHECK(msg.header.frame_id == "map", "frame_id attendu = map.");
    CHECK(msg.poses.size() == 6, "6 poses attendues dans nav_msgs::msg::Path.");
    CHECK(approx_eq(msg.poses.front().pose.position.x, 1.0, 1e-6), "x depart invalide.");
    CHECK(approx_eq(msg.poses.front().pose.position.y, 5.0, 1e-6), "y depart invalide.");
    CHECK(approx_eq(msg.poses.back().pose.position.x, 9.0, 1e-6), "x arrivee invalide.");
    CHECK(approx_eq(msg.poses.back().pose.position.y, 5.0, 1e-6), "y arrivee invalide.");

    for (const auto& pose : msg.poses) {
        CHECK(pose.header.frame_id == "map", "pose.header.frame_id attendu = map.");
        const auto& q = pose.pose.orientation;
        const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        CHECK(approx_eq(norm_sq, 1.0, 1e-9), "Quaternion non unitaire.");
    }

    // Modes Dubins et Diff via path_msg
    const nav_msgs::msg::Path msg_dub =
        planner.path_msg(start, goal, PlannerMode::DUBINS, "map", builtin_interfaces::msg::Time{}, true, false, 0.1);
    CHECK(!msg_dub.poses.empty(), "path_msg(DUBINS) non vide attendu.");
    CHECK(approx_eq(msg_dub.poses.back().pose.position.x, 9.0, 1e-3), "x arrivee Dubins.");

    const nav_msgs::msg::Path msg_diff =
        planner.path_msg(start, goal, PlannerMode::DIFF, "map", builtin_interfaces::msg::Time{}, true, false, 0.1);
    CHECK(!msg_diff.poses.empty(), "path_msg(DIFF) non vide attendu.");
    CHECK(approx_eq(msg_diff.poses.back().pose.position.x, 9.0, 1e-3), "x arrivee Diff.");

    // Projection 2D automatique avec start/goal ayant z != 0
    geometry_msgs::msg::PoseStamped start_z = start;
    start_z.pose.position.z = 0.15;
    geometry_msgs::msg::PoseStamped goal_z = goal;
    goal_z.pose.position.z = -0.002;
    const nav_msgs::msg::Path msg_z = planner.path_msg(start_z, goal_z, "map");
    CHECK(msg_z.poses.size() == 6, "6 poses attendues dans nav_msgs::msg::Path avec z != 0.");
    for (const auto& pose : msg_z.poses) {
        CHECK(pose.pose.position.z == 0.0, "Chaque pose projetee doit avoir z == 0.0.");
    }

    // Cas sans chemin (depart hors carte)
    geometry_msgs::msg::PoseStamped out_of_map = start;
    out_of_map.pose.position.x = -5.0;
    const nav_msgs::msg::Path empty_msg = planner.path_msg(out_of_map, goal, "map");
    CHECK(empty_msg.header.frame_id == "map", "frame_id attendu = map (chemin vide).");
    CHECK(empty_msg.poses.empty(), "poses vide attendu hors carte.");

    std::cout << "[OK] ros2_path_msg (" << msg.poses.size() << " graph, "
              << msg_dub.poses.size() << " dubins, " << msg_diff.poses.size() << " diff)\n";
}
#endif

}  // namespace

int main() {
    try {
        test_fraction_parsing();
        test_geometry3d();
        test_map();
        test_path_finding();
        test_dubins();
        test_diff_drive();
        test_path_duration();
        test_integration_complete();
        test_path_planner();
#ifdef NANTROBOT_ENABLE_ROS2
        test_ros2_path_msg();
#endif
        std::cout << "\nTous les tests sont passes avec succes.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "\n[ERREUR] " << e.what() << "\n";
        return 1;
    }
}
