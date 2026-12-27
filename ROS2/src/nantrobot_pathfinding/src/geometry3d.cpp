#include "nantrobot_pathfinding/geometry3d.hpp"

#include <algorithm>
#include <array>
#include <map>
#include <optional>
#include <set>

namespace nantrobot {

namespace {

Edge3D cle_arete_non_orientee(const Vec3& u, const Vec3& v) {
    return (u < v) ? Edge3D{u, v} : Edge3D{v, u};
}

bool avant_horaire(const Vec2& d_back, const Vec2& a, const Vec2& b) {
    auto demi = [&](const Vec2& d) -> int {
        Fraction c = d_back.first * d.second - d_back.second * d.first;
        if (c < 0) return 0;
        if (c == 0 && (d_back.first * d.first + d_back.second * d.second) < 0) return 1;
        return 2;
    };
    int ha = demi(a);
    int hb = demi(b);
    if (ha != hb) return ha < hb;
    return (a.first * b.second - a.second * b.first) < 0;
}

}  // namespace

// ============================================================================
// Segment
// ============================================================================

Segment::Segment(const Vec3& a_, const Vec3& b_, const Vec3& outward_normal_)
    : a(a_), b(b_), direction(b_ - a_), outward_normal(outward_normal_) {
    if (a == b) {
        throw std::invalid_argument("Un segment ne peut pas avoir deux extremites confondues.");
    }
    if (a.x <= b.x) { min_x = a.x; max_x = b.x; } else { min_x = b.x; max_x = a.x; }
    if (a.y <= b.y) { min_y = a.y; max_y = b.y; } else { min_y = b.y; max_y = a.y; }
    if (a.z <= b.z) { min_z = a.z; max_z = b.z; } else { min_z = b.z; max_z = a.z; }
}

bool Segment::contains(const Vec3& p) const {
    if (!(min_x <= p.x && p.x <= max_x &&
          min_y <= p.y && p.y <= max_y &&
          min_z <= p.z && p.z <= max_z)) {
        return false;
    }
    return (p - a).cross(direction).is_zero();
}

// ============================================================================
// Surface
// ============================================================================

Surface::Surface(const std::vector<Vec3>& verts) : vertices(verts) {
    const std::size_t n = vertices.size();
    if (n < 3) {
        throw std::invalid_argument("Une surface doit contenir au moins 3 sommets.");
    }

    const Vec3& p0 = vertices[0];
    Vec3 norm = Vec3::zero();
    for (std::size_t i = 1; i + 1 < n; ++i) {
        norm = norm + (vertices[i] - p0).cross(vertices[i + 1] - p0);
    }
    if (norm.is_zero()) {
        throw std::invalid_argument("Surface degeneree : aire algebrique nulle.");
    }

    for (std::size_t i = 1; i < n; ++i) {
        if ((vertices[i] - p0).dot(norm) != 0) {
            throw std::invalid_argument("Les sommets de la surface ne sont pas coplanaires.");
        }
    }

    origin = p0;
    normal = norm;

    segments.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const Vec3& u = vertices[i];
        const Vec3& v = vertices[(i + 1) % n];
        segments.emplace_back(u, v, (v - u).cross(normal));
    }

    min_x = max_x = vertices[0].x;
    min_y = max_y = vertices[0].y;
    min_z = max_z = vertices[0].z;
    for (std::size_t i = 1; i < n; ++i) {
        if (vertices[i].x < min_x) min_x = vertices[i].x;
        if (vertices[i].x > max_x) max_x = vertices[i].x;
        if (vertices[i].y < min_y) min_y = vertices[i].y;
        if (vertices[i].y > max_y) max_y = vertices[i].y;
        if (vertices[i].z < min_z) min_z = vertices[i].z;
        if (vertices[i].z > max_z) max_z = vertices[i].z;
    }

    Fraction ax = abs_fraction(normal.x);
    Fraction ay = abs_fraction(normal.y);
    Fraction az = abs_fraction(normal.z);
    if (az >= ax && az >= ay) {
        proj_axes_ = (normal.z > 0) ? std::make_pair(0, 1) : std::make_pair(1, 0);
    } else if (ax >= ay) {
        proj_axes_ = (normal.x > 0) ? std::make_pair(1, 2) : std::make_pair(2, 1);
    } else {
        proj_axes_ = (normal.y > 0) ? std::make_pair(2, 0) : std::make_pair(0, 2);
    }

    segments_2d_.reserve(n);
    for (const auto& seg : segments) {
        segments_2d_.emplace_back(project_2d(seg.a), project_2d(seg.b));
    }
}

Vec2 Surface::project_2d(const Vec3& p) const {
    return {p[proj_axes_.first], p[proj_axes_.second]};
}

Location Surface::locate(const Vec3& m) const {
    if (!(min_x <= m.x && m.x <= max_x &&
          min_y <= m.y && m.y <= max_y &&
          min_z <= m.z && m.z <= max_z)) {
        return Location::EXTERIOR;
    }
    if ((m - origin).dot(normal) != 0) {
        return Location::EXTERIOR;
    }

    for (const auto& seg : segments) {
        if (seg.contains(m)) {
            return Location::BOUNDARY;
        }
    }

    auto [mx, my] = project_2d(m);
    int64_t k = 1;
    while (true) {
        Fraction dx(1);
        Fraction dy(k);
        std::optional<Fraction> best_t;
        std::optional<Fraction> best_dot;
        bool degenerate = false;

        for (const auto& [a2, b2] : segments_2d_) {
            Fraction ex = b2.first - a2.first;
            Fraction ey = b2.second - a2.second;
            Fraction wx = a2.first - mx;
            Fraction wy = a2.second - my;

            Fraction denom = dx * ey - dy * ex;
            if (denom == 0) {
                if (wx * dy - wy * dx == 0) {
                    degenerate = true;
                    break;
                }
                continue;
            }

            Fraction t = (wx * ey - wy * ex) / denom;
            if (t <= 0) continue;
            if (best_t.has_value() && t > *best_t) continue;

            Fraction u = (wx * dy - wy * dx) / denom;
            if (u < 0 || u > 1) continue;

            if (u == 0 || u == 1) {
                best_t = t;
                degenerate = true;
            } else if (!best_t.has_value() || t < *best_t) {
                best_t = t;
                best_dot = denom;
                degenerate = false;
            } else {
                degenerate = true;
            }
        }

        if (!degenerate) {
            if (!best_t.has_value()) {
                return Location::EXTERIOR;
            }
            return (*best_dot > 0) ? Location::INTERIOR : Location::EXTERIOR;
        }
        ++k;
    }
}

bool Surface::is_in(const Vec3& point, bool include_boundary) const {
    Location status = locate(point);
    return include_boundary ? (status != Location::EXTERIOR) : (status == Location::INTERIOR);
}

Vec3 Surface::point_interieur() const {
    const Segment& seg0 = segments[0];
    Vec3 m = (seg0.a + seg0.b) * Fraction(1, 2);
    auto [mx, my] = project_2d(m);
    auto [ax, ay] = project_2d(seg0.a);
    auto [bx, by] = project_2d(seg0.b);
    Fraction dx = -(by - ay);
    Fraction dy = (bx - ax);

    std::optional<Fraction> best_t;
    for (std::size_t idx = 1; idx < segments_2d_.size(); ++idx) {
        const auto& [c2, e2] = segments_2d_[idx];
        Fraction sx = e2.first - c2.first;
        Fraction sy = e2.second - c2.second;
        Fraction wx = c2.first - mx;
        Fraction wy = c2.second - my;
        Fraction denom = dx * sy - dy * sx;

        if (denom != 0) {
            Fraction t = (wx * sy - wy * sx) / denom;
            Fraction u = (wx * dy - wy * dx) / denom;
            if (t > 0 && u >= 0 && u <= 1) {
                if (!best_t.has_value() || t < *best_t) {
                    best_t = t;
                }
            }
        } else if (wx * dy - wy * dx == 0) {
            for (const auto& pt : {c2, e2}) {
                Fraction t = (dx != 0) ? (pt.first - mx) / dx : (pt.second - my) / dy;
                if (t > 0 && (!best_t.has_value() || t < *best_t)) {
                    best_t = t;
                }
            }
        }
    }

    if (!best_t.has_value()) {
        throw std::runtime_error("Impossible de trouver un point interieur.");
    }

    Fraction t_milieu = *best_t / Fraction(2);
    Fraction px2d = mx + t_milieu * dx;
    Fraction py2d = my + t_milieu * dy;

    int i = proj_axes_.first;
    int j = proj_axes_.second;
    int k = 3 - i - j;
    std::array<Fraction, 3> coords;
    coords[i] = px2d;
    coords[j] = py2d;
    coords[k] = origin[k] - ((px2d - origin[i]) * normal[i] + (py2d - origin[j]) * normal[j]) / normal[k];
    return Vec3(coords[0], coords[1], coords[2]);
}

bool Surface::intersecte_segment(const Segment& seg) const {
    if (seg.max_x < min_x || max_x < seg.min_x ||
        seg.max_y < min_y || max_y < seg.min_y ||
        seg.max_z < min_z || max_z < seg.min_z) {
        return false;
    }

    Fraction da = (seg.a - origin).dot(normal);
    Fraction db = (seg.b - origin).dot(normal);

    if (da == 0 && db == 0) {
        if (is_in(seg.a) || is_in(seg.b)) {
            return true;
        }
        auto [ax, ay] = project_2d(seg.a);
        auto [bx, by] = project_2d(seg.b);
        Fraction dx1 = bx - ax;
        Fraction dy1 = by - ay;
        for (const auto& [c2, e2] : segments_2d_) {
            Fraction dx2 = e2.first - c2.first;
            Fraction dy2 = e2.second - c2.second;
            Fraction wx = c2.first - ax;
            Fraction wy = c2.second - ay;
            Fraction denom = dx1 * dy2 - dy1 * dx2;
            if (denom != 0) {
                Fraction t = (wx * dy2 - wy * dx2) / denom;
                Fraction u = (wx * dy1 - wy * dx1) / denom;
                if (t >= 0 && t <= 1 && u >= 0 && u <= 1) {
                    return true;
                }
            }
        }
        return false;
    }

    if (da * db > 0) {
        return false;
    }

    Fraction t = -da / (db - da);
    Vec3 impact = seg.a + t * seg.direction;
    return is_in(impact, true);
}

bool Surface::est_coplanaire(const Surface& other) const {
    return normal.cross(other.normal).is_zero() &&
           (other.origin - origin).dot(normal) == 0;
}

std::vector<Edge3D> Surface::segments_orientes_selon(const Vec3& ref_normal) const {
    std::vector<Edge3D> res;
    res.reserve(segments.size());
    if (normal.dot(ref_normal) > 0) {
        for (const auto& seg : segments) {
            res.emplace_back(seg.a, seg.b);
        }
    } else {
        for (auto it = segments.rbegin(); it != segments.rend(); ++it) {
            res.emplace_back(it->b, it->a);
        }
    }
    return res;
}

bool Surface::meme_sens_bord(
    const Vec3& u, const Vec3& v, const Vec3& mid, const Vec3& ref_normal
) const {
    bool meme_orient = normal.dot(ref_normal) > 0;
    for (const auto& seg : segments) {
        if (seg.contains(mid)) {
            Vec3 dir = meme_orient ? seg.direction : -seg.direction;
            return (v - u).dot(dir) > 0;
        }
    }
    return false;
}

std::vector<Edge3D> Surface::decouper_segments(
    const std::vector<Edge3D>& segments_a,
    const std::vector<Edge3D>& segments_b
) const {
    std::vector<Edge3D> resultat;

    for (const auto& [a, b] : segments_a) {
        Vec2 a2 = project_2d(a);
        Vec2 b2 = project_2d(b);
        Fraction dx1 = b2.first - a2.first;
        Fraction dy1 = b2.second - a2.second;
        std::set<Fraction> coupes = {Fraction(0), Fraction(1)};

        for (const auto& [c, d] : segments_b) {
            Vec2 c2 = project_2d(c);
            Vec2 d2 = project_2d(d);
            Fraction dx2 = d2.first - c2.first;
            Fraction dy2 = d2.second - c2.second;
            Fraction wx = c2.first - a2.first;
            Fraction wy = c2.second - a2.second;
            Fraction denom = dx1 * dy2 - dy1 * dx2;

            if (denom != 0) {
                Fraction t = (wx * dy2 - wy * dx2) / denom;
                Fraction u = (wx * dy1 - wy * dx1) / denom;
                if (t > 0 && t < 1 && u >= 0 && u <= 1) {
                    coupes.insert(t);
                }
            } else if (wx * dy1 - wy * dx1 == 0) {
                Fraction tc, td;
                if (dx1 != 0) {
                    tc = (c2.first - a2.first) / dx1;
                    td = (d2.first - a2.first) / dx1;
                } else if (dy1 != 0) {
                    tc = (c2.second - a2.second) / dy1;
                    td = (d2.second - a2.second) / dy1;
                } else {
                    continue;
                }
                if (tc > 0 && tc < 1) coupes.insert(tc);
                if (td > 0 && td < 1) coupes.insert(td);
            }
        }

        std::vector<Vec3> pts;
        pts.reserve(coupes.size());
        for (const auto& t : coupes) {
            pts.push_back(a + t * (b - a));
        }
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            if (pts[i] != pts[i + 1]) {
                resultat.emplace_back(pts[i], pts[i + 1]);
            }
        }
    }

    return resultat;
}

std::vector<Surface> Surface::reconstruire_surfaces(const std::vector<Edge3D>& aretes) const {
    std::map<Vec3, std::vector<Vec3>> depart;
    for (const auto& [u, v] : aretes) {
        depart[u].push_back(v);
    }

    std::vector<Surface> resultats;
    while (!depart.empty()) {
        auto it_debut = depart.begin();
        Vec3 debut = it_debut->first;
        Vec3 suivant = it_debut->second.back();
        it_debut->second.pop_back();
        if (it_debut->second.empty()) {
            depart.erase(it_debut);
        }

        std::vector<Vec3> cycle = {debut, suivant};
        while (cycle.back() != debut) {
            const Vec3& prec = cycle[cycle.size() - 2];
            const Vec3& cour = cycle.back();
            auto& candidats = depart.at(cour);

            std::size_t idx_choisi = 0;
            if (candidats.size() > 1) {
                Vec2 prec2 = project_2d(prec);
                Vec2 cour2 = project_2d(cour);
                Vec2 d_back = {prec2.first - cour2.first, prec2.second - cour2.second};
                Vec2 c0 = project_2d(candidats[0]);
                Vec2 meilleur_d = {c0.first - cour2.first, c0.second - cour2.second};
                for (std::size_t idx_c = 1; idx_c < candidats.size(); ++idx_c) {
                    Vec2 ci = project_2d(candidats[idx_c]);
                    Vec2 cand_d = {ci.first - cour2.first, ci.second - cour2.second};
                    if (avant_horaire(d_back, cand_d, meilleur_d)) {
                        idx_choisi = idx_c;
                        meilleur_d = cand_d;
                    }
                }
            }

            suivant = candidats[idx_choisi];
            candidats.erase(candidats.begin() + static_cast<std::ptrdiff_t>(idx_choisi));
            if (candidats.empty()) {
                depart.erase(cour);
            }
            cycle.push_back(suivant);
        }

        cycle.pop_back();
        const std::size_t n = cycle.size();
        std::vector<Vec3> sommets;
        for (std::size_t idx_p = 0; idx_p < n; ++idx_p) {
            const Vec3& p_prec = cycle[(idx_p + n - 1) % n];
            const Vec3& p_cour = cycle[idx_p];
            const Vec3& p_suiv = cycle[(idx_p + 1) % n];
            if (!(p_cour - p_prec).cross(p_suiv - p_cour).is_zero()) {
                sommets.push_back(p_cour);
            }
        }
        resultats.emplace_back(sommets);
    }

    return resultats;
}

bool Surface::is_intersect(const Volume& other, bool include_boundary) const {
    return other.is_intersect(*this, include_boundary);
}

bool Surface::is_intersect(const Surface& other, bool include_boundary) const {
    if (max_x < other.min_x || other.max_x < min_x ||
        max_y < other.min_y || other.max_y < min_y ||
        max_z < other.min_z || other.max_z < min_z) {
        return false;
    }

    if (include_boundary) {
        for (const auto& seg : segments) {
            if (other.intersecte_segment(seg)) return true;
        }
        for (const auto& seg : other.segments) {
            if (intersecte_segment(seg)) return true;
        }
        return false;
    }

    if (est_coplanaire(other)) {
        return !intersection(other).empty();
    }

    Vec3 dir_ligne = normal.cross(other.normal);
    if (dir_ligne.is_zero()) {
        return false;
    }

    std::set<Vec3> points;
    auto collect = [&](const Surface& source, const Surface& cible) {
        for (const auto& seg : source.segments) {
            Fraction da = (seg.a - cible.origin).dot(cible.normal);
            Fraction db = (seg.b - cible.origin).dot(cible.normal);
            if (da == 0) points.insert(seg.a);
            if (db == 0) points.insert(seg.b);
            if (da * db < 0) {
                Fraction t = -da / (db - da);
                points.insert(seg.a + t * seg.direction);
            }
        }
    };
    collect(*this, other);
    collect(other, *this);

    if (points.size() < 2) {
        return false;
    }

    std::vector<Vec3> tries(points.begin(), points.end());
    std::sort(tries.begin(), tries.end(), [&](const Vec3& p, const Vec3& q) {
        return p.dot(dir_ligne) < q.dot(dir_ligne);
    });

    for (std::size_t i = 0; i + 1 < tries.size(); ++i) {
        Vec3 mid = (tries[i] + tries[i + 1]) * Fraction(1, 2);
        if (locate(mid) == Location::INTERIOR && other.locate(mid) == Location::INTERIOR) {
            return true;
        }
    }
    return false;
}

std::vector<Surface> Surface::intersection(const Surface& other) const {
    if (!est_coplanaire(other)) {
        throw std::invalid_argument("Les deux surfaces doivent etre coplanaires.");
    }

    auto segs_a = segments_orientes_selon(normal);
    auto segs_b = other.segments_orientes_selon(normal);

    auto sous_a = decouper_segments(segs_a, segs_b);
    auto sous_b = decouper_segments(segs_b, segs_a);

    std::vector<Edge3D> aretes;
    for (const auto& [u, v] : sous_a) {
        Vec3 mid = (u + v) * Fraction(1, 2);
        Location loc = other.locate(mid);
        if (loc == Location::INTERIOR ||
            (loc == Location::BOUNDARY && other.meme_sens_bord(u, v, mid, normal))) {
            aretes.emplace_back(u, v);
        }
    }
    for (const auto& [u, v] : sous_b) {
        Vec3 mid = (u + v) * Fraction(1, 2);
        if (locate(mid) == Location::INTERIOR) {
            aretes.emplace_back(u, v);
        }
    }

    return reconstruire_surfaces(aretes);
}

std::vector<Surface> Surface::unite(const Surface& other) const {
    if (!est_coplanaire(other)) {
        throw std::invalid_argument("Les deux surfaces doivent etre coplanaires.");
    }

    auto segs_a = segments_orientes_selon(normal);
    auto segs_b = other.segments_orientes_selon(normal);

    auto sous_a = decouper_segments(segs_a, segs_b);
    auto sous_b = decouper_segments(segs_b, segs_a);

    std::vector<Edge3D> aretes;
    for (const auto& [u, v] : sous_a) {
        Vec3 mid = (u + v) * Fraction(1, 2);
        Location loc = other.locate(mid);
        if (loc == Location::EXTERIOR ||
            (loc == Location::BOUNDARY && other.meme_sens_bord(u, v, mid, normal))) {
            aretes.emplace_back(u, v);
        }
    }
    for (const auto& [u, v] : sous_b) {
        Vec3 mid = (u + v) * Fraction(1, 2);
        if (locate(mid) == Location::EXTERIOR) {
            aretes.emplace_back(u, v);
        }
    }

    return reconstruire_surfaces(aretes);
}

Surface Surface::agrandir(const Fraction& dist) const {
    if (dist == 0) {
        return *this;
    }

    std::vector<Edge3D> droites_decalees;
    droites_decalees.reserve(segments.size());
    for (const auto& seg : segments) {
        Fraction norme = sqrt_fraction(seg.outward_normal.dot(seg.outward_normal));
        Vec3 decalage = (dist / norme) * seg.outward_normal;
        droites_decalees.emplace_back(seg.a + decalage, seg.direction);
    }

    const std::size_t n = droites_decalees.size();
    std::vector<Vec3> nouveaux_sommets;
    nouveaux_sommets.reserve(n);

    for (std::size_t idx = 0; idx < n; ++idx) {
        const auto& [a1, d1] = droites_decalees[(idx + n - 1) % n];
        const auto& [a2, d2] = droites_decalees[idx];

        Vec2 a1_2d = project_2d(a1);
        Vec2 a2_2d = project_2d(a2);
        Vec2 p1_2d = project_2d(a1 + d1);
        Vec2 p2_2d = project_2d(a2 + d2);
        Vec2 d1_2d = {p1_2d.first - a1_2d.first, p1_2d.second - a1_2d.second};
        Vec2 d2_2d = {p2_2d.first - a2_2d.first, p2_2d.second - a2_2d.second};

        Fraction denom = d1_2d.first * d2_2d.second - d1_2d.second * d2_2d.first;
        if (denom == 0) {
            nouveaux_sommets.push_back(a2);
        } else {
            Fraction wx = a2_2d.first - a1_2d.first;
            Fraction wy = a2_2d.second - a1_2d.second;
            Fraction t = (wx * d2_2d.second - wy * d2_2d.first) / denom;
            nouveaux_sommets.push_back(a1 + t * d1);
        }
    }

    return Surface(nouveaux_sommets);
}

// ============================================================================
// Volume
// ============================================================================

Volume::Volume(const std::vector<std::vector<Vec3>>& faces, bool check_orientation) {
    if (faces.size() < 4) {
        throw std::invalid_argument("Un volume ferme dans R^3 necessite au moins 4 faces.");
    }

    surfaces.reserve(faces.size());
    for (const auto& face : faces) {
        surfaces.emplace_back(face);
    }

    min_x = surfaces[0].min_x; max_x = surfaces[0].max_x;
    min_y = surfaces[0].min_y; max_y = surfaces[0].max_y;
    min_z = surfaces[0].min_z; max_z = surfaces[0].max_z;
    for (std::size_t i = 1; i < surfaces.size(); ++i) {
        if (surfaces[i].min_x < min_x) min_x = surfaces[i].min_x;
        if (surfaces[i].max_x > max_x) max_x = surfaces[i].max_x;
        if (surfaces[i].min_y < min_y) min_y = surfaces[i].min_y;
        if (surfaces[i].max_y > max_y) max_y = surfaces[i].max_y;
        if (surfaces[i].min_z < min_z) min_z = surfaces[i].min_z;
        if (surfaces[i].max_z > max_z) max_z = surfaces[i].max_z;
    }

    signed_volume = compute_signed_volume();
    if (check_orientation && signed_volume <= 0) {
        throw std::invalid_argument(
            "Volume algebrique non positif : verifiez l'orientation sortante des faces."
        );
    }
}

Fraction Volume::compute_signed_volume() const {
    Fraction six_v(0);
    for (const auto& s : surfaces) {
        six_v += s.origin.dot(s.normal);
    }
    return six_v / Fraction(6);
}

Location Volume::locate(const Vec3& m) const {
    if (!(min_x <= m.x && m.x <= max_x &&
          min_y <= m.y && m.y <= max_y &&
          min_z <= m.z && m.z <= max_z)) {
        return Location::EXTERIOR;
    }

    for (const auto& surf : surfaces) {
        if (surf.locate(m) != Location::EXTERIOR) {
            return Location::BOUNDARY;
        }
    }

    BigInt k = 1;
    while (true) {
        Vec3 d(Fraction(1), Fraction(k), Fraction(k * k));
        std::optional<Fraction> best_t;
        std::optional<Fraction> best_dot;
        bool degenerate = false;

        for (const auto& surf : surfaces) {
            Fraction denom = d.dot(surf.normal);
            Fraction num = (surf.origin - m).dot(surf.normal);

            if (denom == 0) {
                if (num == 0) {
                    degenerate = true;
                    break;
                }
                continue;
            }

            Fraction t = num / denom;
            if (t <= 0) continue;
            if (best_t.has_value() && t > *best_t) continue;

            Vec3 hit = m + t * d;
            Location status = surf.locate(hit);
            if (status == Location::EXTERIOR) continue;

            if (!best_t.has_value() || t < *best_t) {
                best_t = t;
                best_dot = denom;
                degenerate = (status == Location::BOUNDARY);
            } else {
                degenerate = true;
            }
        }

        if (!degenerate) {
            if (!best_t.has_value()) {
                return Location::EXTERIOR;
            }
            return (*best_dot > 0) ? Location::INTERIOR : Location::EXTERIOR;
        }
        ++k;
    }
}

bool Volume::is_in(const Vec3& point, bool include_boundary) const {
    Location status = locate(point);
    return include_boundary ? (status != Location::EXTERIOR) : (status == Location::INTERIOR);
}

bool Volume::aabb_chevauche(const Volume& other, bool strict) const {
    if (strict) {
        return min_x < other.max_x && other.min_x < max_x &&
               min_y < other.max_y && other.min_y < max_y &&
               min_z < other.max_z && other.min_z < max_z;
    }
    return min_x <= other.max_x && other.min_x <= max_x &&
           min_y <= other.max_y && other.min_y <= max_y &&
           min_z <= other.max_z && other.min_z <= max_z;
}

bool Volume::aabb_chevauche(const Surface& other, bool strict) const {
    if (strict) {
        return min_x < other.max_x && other.min_x < max_x &&
               min_y < other.max_y && other.min_y < max_y &&
               min_z < other.max_z && other.min_z < max_z;
    }
    return min_x <= other.max_x && other.min_x <= max_x &&
           min_y <= other.max_y && other.min_y <= max_y &&
           min_z <= other.max_z && other.min_z <= max_z;
}

std::vector<Edge3D> Volume::segments_intersection_plan(
    const Surface& face, const Surface& autre_face
) {
    if (face.max_x < autre_face.min_x || autre_face.max_x < face.min_x ||
        face.max_y < autre_face.min_y || autre_face.max_y < face.min_y ||
        face.max_z < autre_face.min_z || autre_face.max_z < face.min_z) {
        return {};
    }

    if (face.est_coplanaire(autre_face)) {
        std::vector<Edge3D> segs;
        segs.reserve(autre_face.segments.size());
        for (const auto& seg : autre_face.segments) {
            segs.emplace_back(seg.a, seg.b);
        }
        return segs;
    }

    Vec3 dir_ligne = face.normal.cross(autre_face.normal);
    if (dir_ligne.is_zero()) {
        return {};
    }

    std::set<Vec3> points;
    for (const auto& seg : autre_face.segments) {
        Fraction da = (seg.a - face.origin).dot(face.normal);
        Fraction db = (seg.b - face.origin).dot(face.normal);
        if (da == 0) points.insert(seg.a);
        if (db == 0) points.insert(seg.b);
        if (da * db < 0) {
            Fraction t = -da / (db - da);
            points.insert(seg.a + t * seg.direction);
        }
    }

    if (points.size() < 2) {
        return {};
    }

    std::vector<Vec3> tries(points.begin(), points.end());
    std::sort(tries.begin(), tries.end(), [&](const Vec3& p, const Vec3& q) {
        return p.dot(dir_ligne) < q.dot(dir_ligne);
    });

    std::vector<Edge3D> res;
    for (std::size_t i = 0; i + 1 < tries.size(); ++i) {
        Vec3 mid = (tries[i] + tries[i + 1]) * Fraction(1, 2);
        if (autre_face.locate(mid) != Location::EXTERIOR) {
            res.emplace_back(tries[i], tries[i + 1]);
        }
    }
    return res;
}

std::vector<Surface> Volume::partitionner_face(const Surface& face, const Volume& decoupeur) {
    std::vector<Edge3D> coupes;
    for (const auto& g : decoupeur.surfaces) {
        auto segs = segments_intersection_plan(face, g);
        coupes.insert(coupes.end(), segs.begin(), segs.end());
    }
    if (coupes.empty()) {
        return {face};
    }

    while (true) {
        std::vector<Edge3D> tous;
        tous.reserve(face.segments.size() + coupes.size());
        for (const auto& seg : face.segments) {
            tous.emplace_back(seg.a, seg.b);
        }
        tous.insert(tous.end(), coupes.begin(), coupes.end());

        auto sous_segs = face.decouper_segments(tous, tous);
        std::set<Edge3D> uniques;
        for (const auto& [u, v] : sous_segs) {
            uniques.insert(cle_arete_non_orientee(u, v));
        }

        std::map<Vec3, std::vector<Vec3>> depart;
        for (const auto& [u, v] : uniques) {
            Vec3 mid = (u + v) * Fraction(1, 2);
            Location loc = face.locate(mid);
            if (loc == Location::EXTERIOR) continue;
            if (loc == Location::INTERIOR) {
                depart[u].push_back(v);
                depart[v].push_back(u);
            } else {
                if (face.meme_sens_bord(u, v, mid, face.normal)) {
                    depart[u].push_back(v);
                } else {
                    depart[v].push_back(u);
                }
            }
        }

        // Suppression des aretes pendantes (degre 1)
        bool modifie = true;
        while (modifie) {
            modifie = false;
            std::vector<Vec3> cles;
            cles.reserve(depart.size());
            for (const auto& [k, _] : depart) cles.push_back(k);

            for (const auto& sommet : cles) {
                auto it = depart.find(sommet);
                if (it == depart.end() || it->second.size() != 1) continue;
                Vec3 autre = it->second[0];
                auto it_autre = depart.find(autre);
                if (it_autre != depart.end()) {
                    auto& voisins_autre = it_autre->second;
                    auto pos = std::find(voisins_autre.begin(), voisins_autre.end(), sommet);
                    if (pos != voisins_autre.end()) {
                        depart.erase(it);
                        voisins_autre.erase(pos);
                        if (voisins_autre.empty()) {
                            depart.erase(it_autre);
                        }
                        modifie = true;
                    }
                }
            }
        }

        std::vector<Surface> sous_faces;
        std::vector<Vec3> sommets_trous;

        while (!depart.empty()) {
            auto it_debut = depart.begin();
            Vec3 debut = it_debut->first;
            Vec3 suivant = it_debut->second.back();
            it_debut->second.pop_back();
            if (it_debut->second.empty()) {
                depart.erase(it_debut);
            }

            std::vector<Vec3> cycle = {debut, suivant};
            while (cycle.back() != debut) {
                const Vec3& prec = cycle[cycle.size() - 2];
                const Vec3& cour = cycle.back();
                auto& candidats = depart.at(cour);

                std::size_t idx_choisi = 0;
                if (candidats.size() > 1) {
                    Vec2 prec2 = face.project_2d(prec);
                    Vec2 cour2 = face.project_2d(cour);
                    Vec2 d_back = {prec2.first - cour2.first, prec2.second - cour2.second};
                    Vec2 c0 = face.project_2d(candidats[0]);
                    Vec2 meilleur_d = {c0.first - cour2.first, c0.second - cour2.second};
                    for (std::size_t idx_c = 1; idx_c < candidats.size(); ++idx_c) {
                        Vec2 ci = face.project_2d(candidats[idx_c]);
                        Vec2 cand_d = {ci.first - cour2.first, ci.second - cour2.second};
                        if (avant_horaire(d_back, cand_d, meilleur_d)) {
                            idx_choisi = idx_c;
                            meilleur_d = cand_d;
                        }
                    }
                }

                suivant = candidats[idx_choisi];
                candidats.erase(candidats.begin() + static_cast<std::ptrdiff_t>(idx_choisi));
                if (candidats.empty()) {
                    depart.erase(cour);
                }
                cycle.push_back(suivant);
            }

            cycle.pop_back();
            const std::size_t n = cycle.size();
            std::vector<Vec3> sommets;
            for (std::size_t idx_p = 0; idx_p < n; ++idx_p) {
                const Vec3& p_prec = cycle[(idx_p + n - 1) % n];
                const Vec3& p_cour = cycle[idx_p];
                const Vec3& p_suiv = cycle[(idx_p + 1) % n];
                if (!(p_cour - p_prec).cross(p_suiv - p_cour).is_zero()) {
                    sommets.push_back(p_cour);
                }
            }

            if (sommets.size() < 3) continue;

            const Vec3& p0 = sommets[0];
            Vec3 norm_cycle = Vec3::zero();
            for (std::size_t idx_v = 1; idx_v + 1 < sommets.size(); ++idx_v) {
                norm_cycle = norm_cycle + (sommets[idx_v] - p0).cross(sommets[idx_v + 1] - p0);
            }
            if (norm_cycle.is_zero()) continue;

            if (norm_cycle.dot(face.normal) > 0) {
                sous_faces.emplace_back(sommets);
            } else {
                sommets_trous.push_back(sommets[0]);
            }
        }

        if (sommets_trous.empty()) {
            return sous_faces;
        }

        // Coupe horizontale traversant un trou flottant
        const Vec3& p_trou = sommets_trous[0];
        auto [i, j] = face.proj_axes();
        int k = 3 - i - j;
        Fraction x_min = face.vertices[0][i];
        Fraction x_max = face.vertices[0][i];
        for (const auto& v : face.vertices) {
            if (v[i] < x_min) x_min = v[i];
            if (v[i] > x_max) x_max = v[i];
        }
        Fraction y_trou = p_trou[j];

        auto remonter = [&](const Fraction& val_i, const Fraction& val_j) -> Vec3 {
            std::array<Fraction, 3> c;
            c[i] = val_i;
            c[j] = val_j;
            c[k] = face.origin[k] - ((val_i - face.origin[i]) * face.normal[i] +
                                     (val_j - face.origin[j]) * face.normal[j]) / face.normal[k];
            return Vec3(c[0], c[1], c[2]);
        };

        coupes.emplace_back(remonter(x_min, y_trou), remonter(x_max, y_trou));
    }
}

int Volume::orientation_coplanaire(const Surface& sous_face, const Vec3& pt_int) const {
    for (const auto& f : surfaces) {
        if (f.locate(pt_int) != Location::EXTERIOR && f.est_coplanaire(sous_face)) {
            return (f.normal.dot(sous_face.normal) > 0) ? 1 : -1;
        }
    }
    return 0;
}

std::vector<Volume> Volume::assembler_volumes(const std::vector<Surface>& faces) {
    if (faces.empty()) return {};

    std::map<Edge3D, std::vector<std::size_t>> par_arete;
    for (std::size_t idx = 0; idx < faces.size(); ++idx) {
        for (const auto& seg : faces[idx].segments) {
            par_arete[cle_arete_non_orientee(seg.a, seg.b)].push_back(idx);
        }
    }

    std::vector<bool> visites(faces.size(), false);
    std::vector<Volume> volumes;

    for (std::size_t depart = 0; depart < faces.size(); ++depart) {
        if (visites[depart]) continue;
        std::vector<std::size_t> pile = {depart};
        visites[depart] = true;
        std::vector<std::vector<Vec3>> composante;

        while (!pile.empty()) {
            std::size_t cour = pile.back();
            pile.pop_back();
            composante.push_back(faces[cour].vertices);
            for (const auto& seg : faces[cour].segments) {
                for (std::size_t voisin : par_arete[cle_arete_non_orientee(seg.a, seg.b)]) {
                    if (!visites[voisin]) {
                        visites[voisin] = true;
                        pile.push_back(voisin);
                    }
                }
            }
        }

        if (composante.size() >= 4) {
            Volume vol(composante, false);
            if (vol.signed_volume > 0) {
                volumes.push_back(std::move(vol));
            }
        }
    }

    return volumes;
}

bool Volume::is_intersect(const Surface& other, bool include_boundary) const {
    if (!aabb_chevauche(other, !include_boundary)) {
        return false;
    }

    if (!include_boundary) {
        for (const auto& sf : partitionner_face(other, *this)) {
            if (locate(sf.point_interieur()) == Location::INTERIOR) {
                return true;
            }
        }
        return false;
    }

    for (const auto& v : other.vertices) {
        if (is_in(v, true)) return true;
    }
    for (const auto& face : surfaces) {
        if (face.is_intersect(other, true)) return true;
    }
    return false;
}

bool Volume::is_intersect(const Volume& other, bool include_boundary) const {
    if (!aabb_chevauche(other, !include_boundary)) {
        return false;
    }

    if (!include_boundary) {
        return !intersection(other).empty();
    }

    for (const auto& face : surfaces) {
        for (const auto& v : face.vertices) {
            if (other.is_in(v, true)) return true;
        }
    }
    for (const auto& face : other.surfaces) {
        for (const auto& v : face.vertices) {
            if (is_in(v, true)) return true;
        }
    }
    for (const auto& face_a : surfaces) {
        for (const auto& seg_a : face_a.segments) {
            for (const auto& face_b : other.surfaces) {
                if (face_b.intersecte_segment(seg_a)) return true;
            }
        }
    }
    for (const auto& face_b : other.surfaces) {
        for (const auto& seg_b : face_b.segments) {
            for (const auto& face_a : surfaces) {
                if (face_a.intersecte_segment(seg_b)) return true;
            }
        }
    }
    return false;
}

std::vector<Volume> Volume::intersection(const Volume& other) const {
    if (!aabb_chevauche(other, true)) {
        return {};
    }

    std::vector<Surface> faces_retenues;
    for (const auto& face : surfaces) {
        for (const auto& sf : partitionner_face(face, other)) {
            Vec3 pt = sf.point_interieur();
            Location loc = other.locate(pt);
            if (loc == Location::INTERIOR ||
                (loc == Location::BOUNDARY && other.orientation_coplanaire(sf, pt) > 0)) {
                faces_retenues.push_back(sf);
            }
        }
    }
    for (const auto& face : other.surfaces) {
        for (const auto& sf : partitionner_face(face, *this)) {
            if (locate(sf.point_interieur()) == Location::INTERIOR) {
                faces_retenues.push_back(sf);
            }
        }
    }
    return assembler_volumes(faces_retenues);
}

std::vector<Volume> Volume::unite(const Volume& other) const {
    if (!aabb_chevauche(other, false)) {
        return {*this, other};
    }

    std::vector<Surface> faces_retenues;
    for (const auto& face : surfaces) {
        for (const auto& sf : partitionner_face(face, other)) {
            Vec3 pt = sf.point_interieur();
            Location loc = other.locate(pt);
            if (loc == Location::EXTERIOR ||
                (loc == Location::BOUNDARY && other.orientation_coplanaire(sf, pt) > 0)) {
                faces_retenues.push_back(sf);
            }
        }
    }
    for (const auto& face : other.surfaces) {
        for (const auto& sf : partitionner_face(face, *this)) {
            if (locate(sf.point_interieur()) == Location::EXTERIOR) {
                faces_retenues.push_back(sf);
            }
        }
    }
    return assembler_volumes(faces_retenues);
}

std::vector<Surface> Volume::projection_sur_plan(
    const Vec3& origine, const Vec3& normale
) const {
    Fraction norm_sq = normale.dot(normale);
    if (norm_sq == 0) {
        throw std::invalid_argument("Le vecteur normal du plan ne peut pas etre nul.");
    }

    std::vector<Surface> faces_proj;
    for (const auto& surf : surfaces) {
        if (surf.normal.dot(normale) <= 0) continue;
        std::vector<Vec3> sommets_proj;
        sommets_proj.reserve(surf.vertices.size());
        for (const auto& p : surf.vertices) {
            sommets_proj.push_back(p - ((p - origine).dot(normale) / norm_sq) * normale);
        }
        faces_proj.emplace_back(sommets_proj);
    }

    std::vector<Surface> resultat;
    for (const auto& face : faces_proj) {
        std::vector<Surface> en_attente = {face};
        while (!en_attente.empty()) {
            Surface courante = std::move(en_attente.back());
            en_attente.pop_back();
            bool fusionnee = false;
            for (std::size_t idx = 0; idx < resultat.size(); ++idx) {
                auto fusion = resultat[idx].unite(courante);
                if (fusion.size() == 1) {
                    resultat.erase(resultat.begin() + static_cast<std::ptrdiff_t>(idx));
                    en_attente.push_back(std::move(fusion[0]));
                    fusionnee = true;
                    break;
                }
            }
            if (!fusionnee) {
                resultat.push_back(std::move(courante));
            }
        }
    }

    return resultat;
}

std::vector<Surface> Volume::projection_sur_surface(const Surface& cible) const {
    auto ombres = projection_sur_plan(cible.origin, cible.normal);
    std::vector<Surface> resultat;
    for (const auto& ombre : ombres) {
        auto inter = ombre.intersection(cible);
        resultat.insert(resultat.end(), inter.begin(), inter.end());
    }
    return resultat;
}

Vec3 Volume::intersection_trois_plans(
    const Vec3& n1, const Fraction& d1,
    const Vec3& n2, const Fraction& d2,
    const Vec3& n3, const Fraction& d3
) {
    Vec3 c23 = n2.cross(n3);
    Fraction det = n1.dot(c23);
    if (det == 0) {
        throw std::invalid_argument("Les trois plans ne se coupent pas en un point unique.");
    }
    Vec3 num = d1 * c23 + d2 * n3.cross(n1) + d3 * n1.cross(n2);
    return (Fraction(1) / det) * num;
}

Volume Volume::agrandir(const Fraction& dist) const {
    if (dist == 0) {
        return *this;
    }

    using Plan = std::pair<Vec3, Fraction>;
    std::vector<Plan> plans_decales;
    plans_decales.reserve(surfaces.size());
    for (const auto& surf : surfaces) {
        Fraction norme = sqrt_fraction(surf.normal.dot(surf.normal));
        Fraction d_nouveau = surf.normal.dot(surf.origin) + dist * norme;
        plans_decales.emplace_back(surf.normal, d_nouveau);
    }

    std::map<Vec3, std::vector<Plan>> plans_par_sommet;
    for (std::size_t idx = 0; idx < surfaces.size(); ++idx) {
        const auto& plan = plans_decales[idx];
        for (const auto& v : surfaces[idx].vertices) {
            auto& liste = plans_par_sommet[v];
            bool deja = false;
            for (const auto& [n, _] : liste) {
                if (n.cross(plan.first).is_zero() && n.dot(plan.first) > 0) {
                    deja = true;
                    break;
                }
            }
            if (!deja) {
                liste.push_back(plan);
            }
        }
    }

    std::map<Vec3, Vec3> nouveaux_sommets;
    for (const auto& [v, plans] : plans_par_sommet) {
        const std::size_t nb = plans.size();
        if (nb == 1) {
            const auto& [n1, d1] = plans[0];
            Fraction t = (d1 - n1.dot(v)) / n1.dot(n1);
            nouveaux_sommets[v] = v + t * n1;
        } else if (nb == 2) {
            const auto& [n1, d1] = plans[0];
            const auto& [n2, d2] = plans[1];
            Vec3 n3 = n1.cross(n2);
            Fraction d3 = n3.dot(v);
            nouveaux_sommets[v] = intersection_trois_plans(n1, d1, n2, d2, n3, d3);
        } else {
            bool found = false;
            std::size_t ia = 0, ib = 0, ic = 0;
            for (std::size_t a = 0; a < nb && !found; ++a) {
                for (std::size_t b = a + 1; b < nb && !found; ++b) {
                    for (std::size_t c = b + 1; c < nb && !found; ++c) {
                        if (plans[a].first.dot(plans[b].first.cross(plans[c].first)) != 0) {
                            ia = a; ib = b; ic = c;
                            found = true;
                        }
                    }
                }
            }
            if (!found) {
                throw std::invalid_argument("Impossible de calculer le nouveau sommet : plans degeneres.");
            }
            Vec3 v_new = intersection_trois_plans(
                plans[ia].first, plans[ia].second,
                plans[ib].first, plans[ib].second,
                plans[ic].first, plans[ic].second
            );
            for (const auto& [n_k, d_k] : plans) {
                if (n_k.dot(v_new) != d_k) {
                    throw std::invalid_argument(
                        "Sommet a >= 4 faces ne se coupant plus en un point unique apres decalage."
                    );
                }
            }
            nouveaux_sommets[v] = v_new;
        }
    }

    std::vector<std::vector<Vec3>> nouvelles_faces;
    nouvelles_faces.reserve(surfaces.size());
    for (const auto& surf : surfaces) {
        std::vector<Vec3> face;
        face.reserve(surf.vertices.size());
        for (const auto& v : surf.vertices) {
            face.push_back(nouveaux_sommets.at(v));
        }
        nouvelles_faces.push_back(std::move(face));
    }
    return Volume(nouvelles_faces);
}

// ============================================================================
// Helpers
// ============================================================================

Volume make_l_prism() {
    std::vector<std::pair<int, int>> base_2d = {
        {0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}
    };
    std::vector<Vec3> bottom;
    for (auto it = base_2d.rbegin(); it != base_2d.rend(); ++it) {
        bottom.push_back(Vec3::from(it->first, it->second, 0));
    }
    std::vector<Vec3> top;
    for (const auto& [x, y] : base_2d) {
        top.push_back(Vec3::from(x, y, 2));
    }
    std::vector<std::vector<Vec3>> faces = {bottom, top};
    const std::size_t n = base_2d.size();
    for (std::size_t i = 0; i < n; ++i) {
        auto [x0, y0] = base_2d[i];
        auto [x1, y1] = base_2d[(i + 1) % n];
        faces.push_back({
            Vec3::from(x0, y0, 0), Vec3::from(x1, y1, 0),
            Vec3::from(x1, y1, 2), Vec3::from(x0, y0, 2)
        });
    }
    return Volume(faces);
}

Volume make_box(
    const Fraction& x0, const Fraction& y0, const Fraction& z0,
    const Fraction& x1, const Fraction& y1, const Fraction& z1
) {
    return Volume({
        {Vec3(x0, y0, z0), Vec3(x0, y1, z0), Vec3(x1, y1, z0), Vec3(x1, y0, z0)},
        {Vec3(x0, y0, z1), Vec3(x1, y0, z1), Vec3(x1, y1, z1), Vec3(x0, y1, z1)},
        {Vec3(x0, y0, z0), Vec3(x1, y0, z0), Vec3(x1, y0, z1), Vec3(x0, y0, z1)},
        {Vec3(x0, y1, z0), Vec3(x0, y1, z1), Vec3(x1, y1, z1), Vec3(x1, y1, z0)},
        {Vec3(x0, y0, z0), Vec3(x0, y0, z1), Vec3(x0, y1, z1), Vec3(x0, y1, z0)},
        {Vec3(x1, y0, z0), Vec3(x1, y1, z0), Vec3(x1, y1, z1), Vec3(x1, y0, z1)},
    });
}

}  // namespace nantrobot