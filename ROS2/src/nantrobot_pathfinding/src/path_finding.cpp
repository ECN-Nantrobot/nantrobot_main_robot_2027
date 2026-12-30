#include "nantrobot_pathfinding/path_finding.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <tuple>
#include <utility>

namespace nantrobot {

namespace {

double dist_3d(const Vec3& p, const Vec3& q) {
    const double dx = to_double(q.x - p.x);
    const double dy = to_double(q.y - p.y);
    const double dz = to_double(q.z - p.z);
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::vector<Edge3D> couper(const Vec3& p, const Vec3& q, const Surface& s) {
    std::vector<Edge3D> segs_s;
    segs_s.reserve(s.segments.size());
    for (const auto& seg : s.segments) {
        segs_s.emplace_back(seg.a, seg.b);
    }
    return s.decouper_segments({{p, q}}, segs_s);
}

const Surface* premier_obstacle(
    const Vec3& p,
    const Vec3& q,
    const std::vector<Surface>& obstacles,
    const Surface& dim,
    const std::set<const Surface*>& explores
) {
    std::optional<Fraction> best_d_new;
    const Surface* best_obs_new = nullptr;
    std::optional<Fraction> best_d_any;
    const Surface* best_obs_any = nullptr;

    for (const auto& obs : obstacles) {
        for (const auto& [u, v] : couper(p, q, obs)) {
            Vec3 mid = (u + v) * Fraction(1, 2);
            Location loc = obs.locate(mid);
            if (loc == Location::INTERIOR ||
                (loc == Location::BOUNDARY && dim.locate(mid) == Location::BOUNDARY)) {
                Fraction d = (u - p).dot(u - p);
                if (!best_d_any.has_value() || d < *best_d_any) {
                    best_d_any = d;
                    best_obs_any = &obs;
                }
                if (explores.count(&obs) == 0) {
                    if (!best_d_new.has_value() || d < *best_d_new) {
                        best_d_new = d;
                        best_obs_new = &obs;
                    }
                }
                break;
            }
        }
    }

    return (best_obs_new != nullptr) ? best_obs_new : best_obs_any;
}

std::optional<std::pair<std::vector<Vec3>, double>> dijkstra(
    const std::map<Vec3, std::vector<Vec3>>& graphe,
    const Vec3& a,
    const Vec3& b
) {
    using Entry = std::tuple<double, std::size_t, Vec3>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> tas;
    std::map<Vec3, double> dist;
    std::map<Vec3, std::optional<Vec3>> prec;

    std::size_t c = 0;
    tas.emplace(0.0, c, a);
    dist[a] = 0.0;
    prec[a] = std::nullopt;

    while (!tas.empty()) {
        auto [d, tie_id, u] = tas.top();
        (void)tie_id;
        tas.pop();

        if (u == b) {
            std::vector<Vec3> chemin;
            std::optional<Vec3> cour = b;
            while (cour.has_value()) {
                chemin.push_back(*cour);
                cour = prec.at(*cour);
            }
            std::reverse(chemin.begin(), chemin.end());
            return std::make_pair(std::move(chemin), d);
        }

        if (d > dist.at(u)) {
            continue;
        }

        for (const auto& v : graphe.at(u)) {
            double nd = d + dist_3d(u, v);
            auto it = dist.find(v);
            if (it == dist.end() || nd < it->second) {
                dist[v] = nd;
                prec[v] = u;
                ++c;
                tas.emplace(nd, c, v);
            }
        }
    }

    return std::nullopt;
}

}  // namespace

std::optional<std::vector<Vec3>> path_find(
    const Map2D& map,
    const Vec3& a,
    const Vec3& b
) {
    const Surface& dim = map.dimension;
    const auto& obstacles = map.obstacles;

    if (!dim.is_in(a) || !dim.is_in(b)) {
        return std::nullopt;
    }
    for (const auto& obs : obstacles) {
        if (obs.locate(a) == Location::INTERIOR || obs.locate(b) == Location::INTERIOR) {
            return std::nullopt;
        }
    }
    if (a == b) {
        return std::vector<Vec3>{a};
    }

    std::map<Vec3, std::vector<Vec3>> graphe;
    graphe[a] = {};
    graphe[b] = {};

    std::set<const Surface*> explores;
    std::set<Edge3D> testees;

    using Candidate = std::tuple<double, std::size_t, Vec3, Vec3>;
    std::priority_queue<Candidate, std::vector<Candidate>, std::greater<Candidate>> pile;
    std::size_t c = 0;
    pile.emplace(0.0, c, a, b);

    std::optional<std::vector<Vec3>> meilleur_chemin;
    double meilleure_dist = std::numeric_limits<double>::infinity();

    auto ajouter = [&](const Surface* surf) {
        if (explores.count(surf) > 0) {
            return;
        }
        explores.insert(surf);

        for (const auto& v : surf->vertices) {
            if (graphe.count(v) > 0) {
                continue;
            }
            bool dans_dim = (surf == &dim)
                                ? dim.is_in(v)
                                : (dim.locate(v) == Location::INTERIOR);
            if (!dans_dim) {
                continue;
            }
            bool dans_obs = false;
            for (const auto& o : obstacles) {
                if (o.locate(v) == Location::INTERIOR) {
                    dans_obs = true;
                    break;
                }
            }
            if (dans_obs) {
                continue;
            }

            for (const auto& [u, _] : graphe) {
                double d = dist_3d(u, v);
                double prio = std::min(
                    dist_3d(a, u) + d + dist_3d(v, b),
                    dist_3d(a, v) + d + dist_3d(u, b)
                );
                ++c;
                pile.emplace(prio, c, u, v);
            }
            graphe[v] = {};
        }
    };

    while (!pile.empty()) {
        auto [prio, tie_id, u, v] = pile.top();
        (void)tie_id;
        if (prio >= meilleure_dist + 1e-12) {
            break;
        }
        pile.pop();

        Edge3D cle = (u < v) ? Edge3D{u, v} : Edge3D{v, u};
        if (testees.count(cle) > 0) {
            continue;
        }
        testees.insert(cle);

        bool sort_de_carte = false;
        for (const auto& [p0, p1] : couper(u, v, dim)) {
            if (dim.locate((p0 + p1) * Fraction(1, 2)) == Location::EXTERIOR) {
                sort_de_carte = true;
                break;
            }
        }
        if (sort_de_carte) {
            ajouter(&dim);
            continue;
        }

        const Surface* obs = premier_obstacle(u, v, obstacles, dim, explores);
        if (obs == nullptr) {
            graphe[u].push_back(v);
            graphe[v].push_back(u);
            if (auto res = dijkstra(graphe, a, b); res.has_value() && res->second < meilleure_dist) {
                meilleure_dist = res->second;
                meilleur_chemin = std::move(res->first);
            }
        } else {
            ajouter(obs);
        }
    }

    return meilleur_chemin;
}

}  // namespace nantrobot
