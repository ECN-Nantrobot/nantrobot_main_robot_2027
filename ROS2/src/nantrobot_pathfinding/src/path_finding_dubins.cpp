#include "nantrobot_pathfinding/path_finding_dubins.hpp"

#include "nantrobot_pathfinding/path_finding.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <queue>
#include <stdexcept>
#include <string>
#include <tuple>

namespace nantrobot {

namespace {

inline double clamp_val(double val, double low, double high) {
    return std::max(low, std::min(high, val));
}

inline double seg_radius(const DubinsSegment& seg, double default_radius) {
    return seg.radius.has_value() ? *seg.radius : default_radius;
}

using Triple = std::array<double, 3>;

std::optional<Triple> solve_lsl(double alpha, double beta, double d) {
    const double sa = std::sin(alpha);
    const double sb = std::sin(beta);
    const double ca = std::cos(alpha);
    const double cb = std::cos(beta);
    const double c_ab = std::cos(alpha - beta);
    const double tmp0 = d + sa - sb;
    const double p_sq = 2.0 + d * d - 2.0 * c_ab + 2.0 * d * (sa - sb);
    if (p_sq < -1e-12) {
        return std::nullopt;
    }
    const double p = std::sqrt(std::max(0.0, p_sq));
    const double tmp1 = std::atan2(cb - ca, tmp0);
    const double t = mod2pi(-alpha + tmp1);
    const double q = mod2pi(beta - tmp1);
    return Triple{t, p, q};
}

std::optional<Triple> solve_rsr(double alpha, double beta, double d) {
    const double sa = std::sin(alpha);
    const double sb = std::sin(beta);
    const double ca = std::cos(alpha);
    const double cb = std::cos(beta);
    const double c_ab = std::cos(alpha - beta);
    const double tmp0 = d - sa + sb;
    const double p_sq = 2.0 + d * d - 2.0 * c_ab + 2.0 * d * (sb - sa);
    if (p_sq < -1e-12) {
        return std::nullopt;
    }
    const double p = std::sqrt(std::max(0.0, p_sq));
    const double tmp1 = std::atan2(ca - cb, tmp0);
    const double t = mod2pi(alpha - tmp1);
    const double q = mod2pi(-beta + tmp1);
    return Triple{t, p, q};
}

std::optional<Triple> solve_lsr(double alpha, double beta, double d) {
    const double sa = std::sin(alpha);
    const double sb = std::sin(beta);
    const double ca = std::cos(alpha);
    const double cb = std::cos(beta);
    const double c_ab = std::cos(alpha - beta);
    const double p_sq = -2.0 + d * d + 2.0 * c_ab + 2.0 * d * (sa + sb);
    if (p_sq < -1e-12) {
        return std::nullopt;
    }
    const double p = std::sqrt(std::max(0.0, p_sq));
    const double tmp2 = std::atan2(-ca - cb, d + sa + sb) - std::atan2(-2.0, p);
    const double t = mod2pi(-alpha + tmp2);
    const double q = mod2pi(-mod2pi(beta) + tmp2);
    return Triple{t, p, q};
}

std::optional<Triple> solve_rsl(double alpha, double beta, double d) {
    const double sa = std::sin(alpha);
    const double sb = std::sin(beta);
    const double ca = std::cos(alpha);
    const double cb = std::cos(beta);
    const double c_ab = std::cos(alpha - beta);
    const double p_sq = -2.0 + d * d + 2.0 * c_ab - 2.0 * d * (sa + sb);
    if (p_sq < -1e-12) {
        return std::nullopt;
    }
    const double p = std::sqrt(std::max(0.0, p_sq));
    const double tmp2 = std::atan2(ca + cb, d - sa - sb) - std::atan2(2.0, p);
    const double t = mod2pi(alpha - tmp2);
    const double q = mod2pi(beta - tmp2);
    return Triple{t, p, q};
}

std::optional<Triple> solve_rlr(double alpha, double beta, double d) {
    const double sa = std::sin(alpha);
    const double sb = std::sin(beta);
    const double ca = std::cos(alpha);
    const double cb = std::cos(beta);
    const double c_ab = std::cos(alpha - beta);
    const double tmp = (6.0 - d * d + 2.0 * c_ab + 2.0 * d * (sa - sb)) / 8.0;
    if (std::abs(tmp) > 1.0 + 1e-12) {
        return std::nullopt;
    }
    const double p = mod2pi(kTwoPi - std::acos(clamp_val(tmp, -1.0, 1.0)));
    const double t = mod2pi(alpha - std::atan2(ca - cb, d - sa + sb) + mod2pi(p / 2.0));
    const double q = mod2pi(alpha - beta - t + mod2pi(p));
    return Triple{t, p, q};
}

std::optional<Triple> solve_lrl(double alpha, double beta, double d) {
    const double sa = std::sin(alpha);
    const double sb = std::sin(beta);
    const double ca = std::cos(alpha);
    const double cb = std::cos(beta);
    const double c_ab = std::cos(alpha - beta);
    const double tmp = (6.0 - d * d + 2.0 * c_ab + 2.0 * d * (sb - sa)) / 8.0;
    if (std::abs(tmp) > 1.0 + 1e-12) {
        return std::nullopt;
    }
    const double p = mod2pi(kTwoPi - std::acos(clamp_val(tmp, -1.0, 1.0)));
    const double t = mod2pi(-alpha - std::atan2(ca - cb, d + sa - sb) + p / 2.0);
    const double q = mod2pi(mod2pi(beta) - alpha - t + mod2pi(p));
    return Triple{t, p, q};
}

struct DubinsWord {
    std::array<char, 3> kinds;
    std::optional<Triple> (*solver)(double, double, double);
};

constexpr std::array<DubinsWord, 6> kDubinsWords = {{
    {{'L', 'S', 'L'}, solve_lsl},
    {{'R', 'S', 'R'}, solve_rsr},
    {{'L', 'S', 'R'}, solve_lsr},
    {{'R', 'S', 'L'}, solve_rsl},
    {{'R', 'L', 'R'}, solve_rlr},
    {{'L', 'R', 'L'}, solve_lrl},
}};

class HolonomicHeuristic2D {
public:
    HolonomicHeuristic2D(
        const CollisionChecker2D& checker,
        double start_x,
        double start_y,
        double goal_x,
        double goal_y,
        double grid_res
    )
        : min_x_(checker.min_x()),
          min_y_(checker.min_y()),
          grid_res_(grid_res),
          nx_(std::max(1, static_cast<int>(std::ceil((checker.max_x() - min_x_) / grid_res)))),
          ny_(std::max(1, static_cast<int>(std::ceil((checker.max_y() - min_y_) / grid_res)))) {
        using Cell = std::pair<int, int>;
        const Cell s_cell = to_cell(start_x, start_y);
        const Cell g_cell = to_cell(goal_x, goal_y);

        std::map<Cell, std::pair<double, double>> coords;
        for (int ix = 0; ix < nx_; ++ix) {
            const double cx = min_x_ + (ix + 0.5) * grid_res_;
            for (int iy = 0; iy < ny_; ++iy) {
                const double cy = min_y_ + (iy + 0.5) * grid_res_;
                if (checker.point_valid(cx, cy)) {
                    coords[{ix, iy}] = {cx, cy};
                }
            }
        }
        if (coords.count(s_cell) == 0) {
            coords[s_cell] = {start_x, start_y};
        }
        if (coords.count(g_cell) == 0) {
            coords[g_cell] = {goal_x, goal_y};
        }

        const double diag_cost = grid_res_ * std::sqrt(2.0);
        const std::array<std::tuple<int, int, double>, 8> neighbors = {{
            {1, 0, grid_res_},
            {-1, 0, grid_res_},
            {0, 1, grid_res_},
            {0, -1, grid_res_},
            {1, 1, diag_cost},
            {1, -1, diag_cost},
            {-1, 1, diag_cost},
            {-1, -1, diag_cost},
        }};

        using Entry = std::pair<double, Cell>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;
        dist_grid_[g_cell] = 0.0;
        pq.push({0.0, g_cell});

        while (!pq.empty()) {
            const auto [d, u] = pq.top();
            pq.pop();
            auto it_du = dist_grid_.find(u);
            if (it_du != dist_grid_.end() && d > it_du->second) {
                continue;
            }
            const auto [ux, uy] = coords.at(u);
            const auto [ix, iy] = u;
            for (const auto& [dx, dy, step_cost] : neighbors) {
                const Cell v{ix + dx, iy + dy};
                auto it_v = coords.find(v);
                if (it_v == coords.end()) {
                    continue;
                }
                const double nd = d + step_cost;
                auto it_dv = dist_grid_.find(v);
                if (it_dv != dist_grid_.end() && nd >= it_dv->second) {
                    continue;
                }
                if (!checker.segment_valid(ux, uy, it_v->second.first, it_v->second.second)) {
                    continue;
                }
                dist_grid_[v] = nd;
                pq.push({nd, v});
            }
        }
    }

    double h_2d(double x, double y) const {
        const auto cell = to_cell(x, y);
        auto it = dist_grid_.find(cell);
        double d = 0.0;
        if (it == dist_grid_.end()) {
            double best = std::numeric_limits<double>::infinity();
            for (int dx = -1; dx <= 1; ++dx) {
                for (int dy = -1; dy <= 1; ++dy) {
                    if (dx == 0 && dy == 0) {
                        continue;
                    }
                    auto it_n = dist_grid_.find({cell.first + dx, cell.second + dy});
                    if (it_n != dist_grid_.end() && it_n->second + grid_res_ < best) {
                        best = it_n->second + grid_res_;
                    }
                }
            }
            if (std::isinf(best)) {
                return std::numeric_limits<double>::infinity();
            }
            d = best;
        } else {
            d = it->second;
        }
        return std::max(0.0, d - 1.5 * grid_res_);
    }

private:
    std::pair<int, int> to_cell(double x, double y) const {
        const int ix = std::max(
            0,
            std::min(nx_ - 1, static_cast<int>(std::floor((x - min_x_) / grid_res_)))
        );
        const int iy = std::max(
            0,
            std::min(ny_ - 1, static_cast<int>(std::floor((y - min_y_) / grid_res_)))
        );
        return {ix, iy};
    }

    double min_x_{0.0};
    double min_y_{0.0};
    double grid_res_{0.1};
    int nx_{1};
    int ny_{1};
    std::map<std::pair<int, int>, double> dist_grid_;
};

std::vector<DubinsSegment> merge_segments(
    const std::vector<DubinsSegment>& segments,
    double default_radius
) {
    std::vector<DubinsSegment> merged;
    for (const auto& seg : segments) {
        if (seg.length <= 1e-12) {
            continue;
        }
        if (!merged.empty() && merged.back().kind == seg.kind) {
            if (seg.kind == 'S' ||
                std::abs(seg_radius(merged.back(), default_radius) -
                         seg_radius(seg, default_radius)) <= 1e-9) {
                std::optional<double> r = std::nullopt;
                if (seg.kind != 'S') {
                    r = seg_radius(merged.back(), default_radius);
                }
                merged.back() = DubinsSegment(seg.kind, merged.back().length + seg.length, r);
                continue;
            }
        }
        std::optional<double> r_keep = (seg.kind == 'S') ? std::nullopt : seg.radius;
        merged.emplace_back(seg.kind, seg.length, r_keep);
    }
    return merged;
}

std::vector<DubinsSegment> tag_segments(
    const std::vector<DubinsSegment>& segments,
    double radius
) {
    std::vector<DubinsSegment> tagged;
    tagged.reserve(segments.size());
    for (const auto& seg : segments) {
        if (seg.length > 1e-12) {
            std::optional<double> r = (seg.kind == 'S') ? std::nullopt : std::optional<double>(radius);
            tagged.emplace_back(seg.kind, seg.length, r);
        }
    }
    return tagged;
}

DubinsPath shortcut_dubins_path(
    const DubinsPath& path,
    const CollisionChecker2D& checker,
    double col_step
) {
    if (path.segments.size() <= 3) {
        return path;
    }

    const double R = path.turning_radius;
    const double r_wide = std::min(3.0 * R, 0.45);
    const double max_piece_len = std::max(0.12, path.length() / 22.0);
    DubinsPath cur_path = path;

    for (int pass = 0; pass < 2; ++pass) {
        std::vector<DubinsSegment> pieces;
        std::vector<Pose2D> poses;
        std::vector<double> cum;

        Pose2D p_curr{cur_path.start.x, cur_path.start.y, mod2pi(cur_path.start.theta)};
        poses.push_back(p_curr);
        cum.push_back(0.0);
        double s_acc = 0.0;

        for (const auto& seg : cur_path.segments) {
            if (seg.length <= 1e-12) {
                continue;
            }
            const double r_seg = seg_radius(seg, R);
            const int n_pieces = std::max(1, static_cast<int>(std::ceil(seg.length / max_piece_len)));
            const double ds = seg.length / n_pieces;
            std::optional<double> r_opt = (seg.kind == 'S') ? std::nullopt : std::optional<double>(r_seg);
            for (int k = 0; k < n_pieces; ++k) {
                pieces.emplace_back(seg.kind, ds, r_opt);
                p_curr = advance_dubins_pose(p_curr, seg.kind, ds, r_seg);
                s_acc += ds;
                poses.push_back(p_curr);
                cum.push_back(s_acc);
            }
        }

        const std::size_t m = pieces.size();
        if (m <= 2) {
            break;
        }
        poses.back() = Pose2D{cur_path.goal.x, cur_path.goal.y, mod2pi(cur_path.goal.theta)};

        std::vector<DubinsSegment> new_segs;
        Pose2D curr = poses.front();
        std::size_t i = 0;
        while (i < m) {
            bool found = false;
            for (std::size_t j = m; j > i + 1; --j) {
                const double orig_len = cum[j] - cum[i];
                const Pose2D& target = poses[j];

                if (r_wide > 1.15 * R) {
                    const DubinsPath cand_w = dubins_shortest_path(curr, target, r_wide);
                    if (cand_w.length() <= orig_len * 1.02 + 1e-6) {
                        const auto tagged_w = tag_segments(cand_w.segments, r_wide);
                        if (checker.curve_valid(curr, tagged_w, R, col_step)) {
                            new_segs.insert(new_segs.end(), tagged_w.begin(), tagged_w.end());
                            for (const auto& s_piece : tagged_w) {
                                curr = advance_dubins_pose(
                                    curr, s_piece.kind, s_piece.length, seg_radius(s_piece, R)
                                );
                            }
                            i = j;
                            found = true;
                            break;
                        }
                    }
                }

                const DubinsPath cand = dubins_shortest_path(curr, target, R);
                if (cand.length() <= orig_len + 1e-6) {
                    const auto tagged = tag_segments(cand.segments, R);
                    if (checker.curve_valid(curr, tagged, R, col_step)) {
                        new_segs.insert(new_segs.end(), tagged.begin(), tagged.end());
                        for (const auto& s_piece : tagged) {
                            curr = advance_dubins_pose(
                                curr, s_piece.kind, s_piece.length, seg_radius(s_piece, R)
                            );
                        }
                        i = j;
                        found = true;
                        break;
                    }
                }
            }

            if (!found) {
                const auto& piece = pieces[i];
                new_segs.push_back(piece);
                curr = advance_dubins_pose(curr, piece.kind, piece.length, seg_radius(piece, R));
                ++i;
            }
        }

        auto merged = merge_segments(new_segs, R);
        const std::size_t prev_count = cur_path.segments.size();
        cur_path = DubinsPath{cur_path.start, cur_path.goal, R, std::move(merged)};
        if (cur_path.segments.size() >= prev_count) {
            break;
        }
    }

    return cur_path;
}

std::vector<double> dedup_angles(const std::vector<double>& angles, double tol = 0.05) {
    std::vector<double> res;
    for (double raw : angles) {
        const double a = mod2pi(raw);
        bool keep = true;
        for (double b : res) {
            if (std::abs(angle_diff(a, b)) < tol) {
                keep = false;
                break;
            }
        }
        if (keep) {
            res.push_back(a);
        }
    }
    return res;
}

std::optional<DubinsPath> best_valid_shot(
    const Pose2D& pose,
    double gx,
    double gy,
    const std::vector<double>& goal_thetas,
    bool extra_bearing,
    double turning_radius,
    const CollisionChecker2D& checker,
    double col_step
) {
    std::vector<double> cands = goal_thetas;
    if (extra_bearing && (std::abs(gx - pose.x) > 1e-9 || std::abs(gy - pose.y) > 1e-9)) {
        const double bearing = mod2pi(std::atan2(gy - pose.y, gx - pose.x));
        bool distinct = true;
        for (double b : cands) {
            if (std::abs(angle_diff(bearing, b)) < 0.05) {
                distinct = false;
                break;
            }
        }
        if (distinct) {
            cands.push_back(bearing);
        }
    }

    std::vector<DubinsPath> shots;
    shots.reserve(cands.size());
    for (double th : cands) {
        shots.push_back(dubins_shortest_path(pose, Pose2D{gx, gy, th}, turning_radius));
    }
    std::sort(shots.begin(), shots.end(), [](const DubinsPath& a, const DubinsPath& b) {
        return a.length() < b.length();
    });

    for (const auto& shot : shots) {
        if (checker.curve_valid(pose, shot.segments, turning_radius, col_step)) {
            return shot;
        }
    }
    return std::nullopt;
}

std::optional<DubinsPath> run_hybrid_astar(
    const CollisionChecker2D& checker,
    const HolonomicHeuristic2D& holonomic,
    bool use_holonomic,
    const Pose2D& start_pose,
    double gx,
    double gy,
    const std::vector<double>& goal_thetas,
    bool free_goal_heading,
    double turning_radius,
    double xy_res,
    int n_head,
    double step_len,
    double col_step,
    int max_iter
) {
    const double dtheta_bin = kTwoPi / static_cast<double>(n_head);
    const double near_shot_thresh = std::max(4.0 * turning_radius, 3.0 * step_len);
    const std::optional<Pose2D> fixed_goal =
        free_goal_heading ? std::nullopt : std::optional<Pose2D>(Pose2D{gx, gy, goal_thetas[0]});

    using CellKey = std::tuple<int, int, int>;
    auto cell_key = [&](const Pose2D& pose) -> CellKey {
        const int ix = static_cast<int>(std::floor(pose.x / xy_res));
        const int iy = static_cast<int>(std::floor(pose.y / xy_res));
        const int ith = static_cast<int>(std::llround(mod2pi(pose.theta) / dtheta_bin)) % n_head;
        return {ix, iy, ith};
    };

    auto heuristic = [&](const Pose2D& pose) -> double {
        const double euclid = std::hypot(gx - pose.x, gy - pose.y);
        double h2d = euclid;
        if (use_holonomic) {
            const double val = holonomic.h_2d(pose.x, pose.y);
            if (!std::isinf(val)) {
                h2d = val;
            }
        }
        if (fixed_goal.has_value()) {
            const DubinsPath shot0 = dubins_shortest_path(pose, *fixed_goal, turning_radius);
            return std::max(shot0.length(), h2d);
        }
        return std::max(euclid, h2d);
    };

    struct NodeEntry {
        Pose2D pose;
        double g{0.0};
        int parent_id{-1};
        std::optional<DubinsSegment> seg_from_parent;
    };

    std::vector<NodeEntry> nodes;
    nodes.push_back(NodeEntry{start_pose, 0.0, -1, std::nullopt});

    std::map<CellKey, double> best_g;
    best_g[cell_key(start_pose)] = 0.0;

    using HeapEntry = std::tuple<double, int, int>;
    std::priority_queue<HeapEntry, std::vector<HeapEntry>, std::greater<HeapEntry>> heap;
    heap.emplace(heuristic(start_pose), 0, 0);
    int tie = 0;

    const double r_wide = 3.0 * turning_radius;
    const double wide_step = std::min(step_len, r_wide * (kPi / 6.0));
    const double tight_step = std::min(step_len, turning_radius * (kPi / 4.0));
    const std::array<std::pair<DubinsSegment, double>, 5> primitives = {{
        {DubinsSegment('S', step_len, std::nullopt), 1.00},
        {DubinsSegment('L', wide_step, r_wide), 1.05},
        {DubinsSegment('R', wide_step, r_wide), 1.05},
        {DubinsSegment('L', tight_step, turning_radius), 1.18},
        {DubinsSegment('R', tight_step, turning_radius), 1.18},
    }};

    std::optional<DubinsPath> best_path;
    double best_cost = std::numeric_limits<double>::infinity();
    int polish_left = 12;

    std::vector<double> far_thetas;
    if (free_goal_heading) {
        const std::size_t n_far = std::min<std::size_t>(2, goal_thetas.size());
        far_thetas.assign(goal_thetas.begin(), goal_thetas.begin() + static_cast<std::ptrdiff_t>(n_far));
    } else {
        far_thetas = goal_thetas;
    }

    int iterations = 0;
    while (!heap.empty() && iterations < max_iter) {
        const auto [f, tie_id, node_id] = heap.top();
        (void)tie_id;
        heap.pop();

        if (f >= best_cost - 1e-6) {
            break;
        }
        if (best_path.has_value()) {
            --polish_left;
            if (polish_left <= 0) {
                break;
            }
        }

        const Pose2D pose = nodes[node_id].pose;
        const double g = nodes[node_id].g;
        const std::optional<char> prev_kind = nodes[node_id].seg_from_parent.has_value()
                                                  ? std::optional<char>(nodes[node_id].seg_from_parent->kind)
                                                  : std::nullopt;
        ++iterations;

        const double dist_goal = std::hypot(gx - pose.x, gy - pose.y);
        const bool is_near = (dist_goal <= near_shot_thresh);
        if (is_near || (iterations % 8 == 0)) {
            const auto shot = best_valid_shot(
                pose,
                gx,
                gy,
                is_near ? goal_thetas : far_thetas,
                free_goal_heading,
                turning_radius,
                checker,
                col_step
            );
            if (shot.has_value()) {
                const double cand_cost = g + shot->length();
                if (cand_cost < best_cost) {
                    std::vector<DubinsSegment> prefix;
                    int cur_id = node_id;
                    while (cur_id != -1) {
                        if (nodes[cur_id].seg_from_parent.has_value()) {
                            prefix.push_back(*nodes[cur_id].seg_from_parent);
                        }
                        cur_id = nodes[cur_id].parent_id;
                    }
                    std::reverse(prefix.begin(), prefix.end());
                    prefix.insert(prefix.end(), shot->segments.begin(), shot->segments.end());
                    auto all_segs = merge_segments(prefix, turning_radius);
                    best_cost = cand_cost;
                    best_path = DubinsPath{start_pose, shot->goal, turning_radius, std::move(all_segs)};
                    if (heap.empty() || best_cost <= std::get<0>(heap.top()) + 1e-6) {
                        break;
                    }
                }
            }
        }

        for (const auto& [prim, curv_mult] : primitives) {
            if (!checker.curve_valid(pose, {prim}, turning_radius, col_step)) {
                continue;
            }
            const double r_prim = seg_radius(prim, turning_radius);
            const Pose2D nxt = advance_dubins_pose(pose, prim.kind, prim.length, r_prim);

            double step_cost = prim.length * curv_mult;
            if (prev_kind.has_value()) {
                if ((*prev_kind == 'L' && prim.kind == 'R') ||
                    (*prev_kind == 'R' && prim.kind == 'L')) {
                    step_cost += 0.15 * prim.length;
                } else if (*prev_kind != prim.kind) {
                    step_cost += 0.02 * prim.length;
                }
            }

            const double ng = g + step_cost;
            if (ng >= best_cost - 1e-6) {
                continue;
            }
            const CellKey key = cell_key(nxt);
            auto it_g = best_g.find(key);
            if (it_g != best_g.end() && ng >= it_g->second - 1e-9) {
                continue;
            }
            best_g[key] = ng;

            const double nf = ng + heuristic(nxt);
            if (nf >= best_cost - 1e-6) {
                continue;
            }
            ++tie;
            const int new_id = static_cast<int>(nodes.size());
            nodes.push_back(NodeEntry{nxt, ng, node_id, prim});
            heap.emplace(nf, tie, new_id);
        }
    }

    return best_path;
}

}  // namespace

double mod2pi(double angle) {
    double r = std::fmod(angle, kTwoPi);
    if (r < 0.0) {
        r += kTwoPi;
    }
    if (r >= kTwoPi) {
        r = 0.0;
    }
    return r;
}

double angle_diff(double a, double b) {
    return mod2pi(a - b + kPi) - kPi;
}

Vec3 Pose2D::to_vec3(const Fraction& z) const {
    return Vec3(
        limit_denominator(to_fraction(x), 1000000LL),
        limit_denominator(to_fraction(y), 1000000LL),
        z
    );
}

DubinsSegment::DubinsSegment(
    char kind_,
    double length_,
    std::optional<double> radius_
)
    : kind(kind_), length(length_), radius(radius_) {
    if (kind != 'L' && kind != 'S' && kind != 'R') {
        throw std::invalid_argument(std::string("Type de segment Dubins invalide : ") + kind);
    }
    if (length < 0.0) {
        throw std::invalid_argument("Longueur de segment Dubins negative.");
    }
    if (radius.has_value() && *radius <= 0.0) {
        throw std::invalid_argument("Rayon de segment Dubins invalide.");
    }
}

Pose2D advance_dubins_pose(
    const Pose2D& pose,
    char kind,
    double dist,
    double turning_radius
) {
    if (dist == 0.0) {
        return Pose2D{pose.x, pose.y, mod2pi(pose.theta)};
    }
    const double th = pose.theta;
    if (kind == 'S') {
        return Pose2D{
            pose.x + dist * std::cos(th),
            pose.y + dist * std::sin(th),
            mod2pi(th)
        };
    }
    const double dth = dist / turning_radius;
    if (kind == 'L') {
        const double new_th = th + dth;
        return Pose2D{
            pose.x + turning_radius * (std::sin(new_th) - std::sin(th)),
            pose.y - turning_radius * (std::cos(new_th) - std::cos(th)),
            mod2pi(new_th)
        };
    }
    if (kind == 'R') {
        const double new_th = th - dth;
        return Pose2D{
            pose.x - turning_radius * (std::sin(new_th) - std::sin(th)),
            pose.y + turning_radius * (std::cos(new_th) - std::cos(th)),
            mod2pi(new_th)
        };
    }
    throw std::invalid_argument(std::string("Type de segment Dubins invalide : ") + kind);
}

double DubinsPath::length() const {
    double total = 0.0;
    for (const auto& seg : segments) {
        total += seg.length;
    }
    return total;
}

Pose2D DubinsPath::pose_at_distance(double s) const {
    const double total = length();
    if (segments.empty() || total <= 1e-12) {
        return Pose2D{goal.x, goal.y, mod2pi(goal.theta)};
    }
    const double s_clamped = clamp_val(s, 0.0, total);
    if (s_clamped >= total - 1e-12) {
        return Pose2D{goal.x, goal.y, mod2pi(goal.theta)};
    }
    Pose2D curr{start.x, start.y, mod2pi(start.theta)};
    double rem = s_clamped;
    for (const auto& seg : segments) {
        const double r = seg_radius(seg, turning_radius);
        if (rem <= seg.length) {
            return advance_dubins_pose(curr, seg.kind, rem, r);
        }
        curr = advance_dubins_pose(curr, seg.kind, seg.length, r);
        rem -= seg.length;
    }
    return Pose2D{goal.x, goal.y, mod2pi(goal.theta)};
}

std::vector<Pose2D> DubinsPath::sample(double step) const {
    if (step <= 0.0) {
        throw std::invalid_argument("Le pas d'echantillonnage doit etre strictement positif.");
    }
    std::vector<Pose2D> poses;
    poses.push_back(Pose2D{start.x, start.y, mod2pi(start.theta)});
    Pose2D curr = poses.front();

    for (const auto& seg : segments) {
        if (seg.length <= 1e-12) {
            continue;
        }
        const double r = seg_radius(seg, turning_radius);
        const double seg_step = (seg.kind == 'S') ? step : std::min(step, r * 0.18);
        const int n_steps = std::max(1, static_cast<int>(std::ceil(seg.length / seg_step)));
        const double ds = seg.length / n_steps;
        for (int k = 0; k < n_steps; ++k) {
            curr = advance_dubins_pose(curr, seg.kind, ds, r);
            poses.push_back(curr);
        }
    }

    if (poses.size() == 1) {
        if (std::hypot(goal.x - curr.x, goal.y - curr.y) > 1e-12) {
            poses.push_back(Pose2D{goal.x, goal.y, mod2pi(goal.theta)});
        }
    } else {
        poses.back() = Pose2D{goal.x, goal.y, mod2pi(goal.theta)};
    }
    return poses;
}

std::vector<Vec3> DubinsPath::to_vec3_list(double step, const Fraction& z) const {
    std::vector<Vec3> pts;
    const auto sampled = sample(step);
    pts.reserve(sampled.size());
    for (const auto& pose : sampled) {
        Vec3 v = pose.to_vec3(z);
        if (pts.empty() || v != pts.back()) {
            pts.push_back(std::move(v));
        }
    }
    return pts;
}

TrapezoidResult trapezoid_profile(
    double d,
    double t,
    double v0,
    double v1,
    double v_max,
    double a_max
) {
    if (d <= 1e-12) {
        return {0.0, 0.0, 0.0};
    }
    if (v_max <= 0.0 || a_max <= 0.0) {
        throw std::invalid_argument(
            "Les limites de vitesse et d'acceleration doivent etre strictement positives."
        );
    }

    v0 = clamp_val(v0, 0.0, v_max);
    v1 = clamp_val(v1, 0.0, v_max);
    const double min_v = std::max(v0, v1);
    const double v_peak_sq = 0.5 * (v0 * v0 + v1 * v1) + a_max * d;
    const double v_peak = (v_peak_sq <= min_v * min_v)
                              ? min_v
                              : std::min(v_max, std::sqrt(v_peak_sq));

    const double t1 = std::max(0.0, (v_peak - v0) / a_max);
    const double s1 = 0.5 * (v0 + v_peak) * t1;
    const double t3 = std::max(0.0, (v_peak - v1) / a_max);
    const double s3 = 0.5 * (v_peak + v1) * t3;
    const double s2 = std::max(0.0, d - s1 - s3);
    const double t2 = (v_peak > 1e-12) ? (s2 / v_peak) : 0.0;
    const double total = t1 + t2 + t3;

    if (t <= 0.0) {
        return {0.0, v0, total};
    }
    if (t >= total) {
        return {d, v1, total};
    }
    if (t < t1) {
        return {std::min(d, v0 * t + 0.5 * a_max * t * t), v0 + a_max * t, total};
    }
    if (t < t1 + t2) {
        const double dt = t - t1;
        return {std::min(d, s1 + v_peak * dt), v_peak, total};
    }
    const double dt_rem = total - t;
    return {
        std::max(0.0, d - (v1 * dt_rem + 0.5 * a_max * dt_rem * dt_rem)),
        v1 + a_max * dt_rem,
        total
    };
}

DubinsTimeProfile::DubinsTimeProfile(
    const DubinsPath& path,
    double v_max,
    double a_max,
    double omega_max,
    double alpha_max
)
    : path_(path) {
    if (v_max <= 0.0 || a_max <= 0.0 || omega_max <= 0.0 || alpha_max <= 0.0) {
        throw std::invalid_argument(
            "Toutes les limites cinematiques (v, a, omega, alpha) doivent etre > 0."
        );
    }

    for (const auto& seg : path.segments) {
        if (seg.length > 1e-12) {
            segs_.push_back(seg);
        }
    }

    const std::size_t n = segs_.size();
    if (n == 0) {
        v_j_ = {0.0};
        total_duration_ = 0.0;
        return;
    }

    radii_.reserve(n);
    kappas_.reserve(n);
    v_lim_.reserve(n);
    a_lim_.reserve(n);
    for (const auto& seg : segs_) {
        const double r = seg_radius(seg, path.turning_radius);
        radii_.push_back(r);
        if (seg.kind == 'S') {
            kappas_.push_back(0.0);
            v_lim_.push_back(v_max);
            a_lim_.push_back(a_max);
        } else {
            kappas_.push_back((seg.kind == 'L') ? (1.0 / r) : (-1.0 / r));
            v_lim_.push_back(std::min(v_max, omega_max * r));
            a_lim_.push_back(std::min(a_max, alpha_max * r));
        }
    }

    v_j_.assign(n + 1, 0.0);
    for (std::size_t j = 1; j < n; ++j) {
        const double k_prev = kappas_[j - 1];
        const double k_next = kappas_[j];
        if (k_prev * k_next < 0.0) {
            v_j_[j] = 0.0;
        } else if (std::abs(k_next - k_prev) > 1e-9) {
            v_j_[j] = std::min({
                v_lim_[j - 1],
                v_lim_[j],
                alpha_max * 0.15 / std::abs(k_next - k_prev)
            });
        } else {
            v_j_[j] = std::min(v_lim_[j - 1], v_lim_[j]);
        }
    }

    for (std::size_t k = 0; k < n; ++k) {
        const double lk = segs_[k].length;
        v_j_[k + 1] = std::min(v_j_[k + 1], std::sqrt(v_j_[k] * v_j_[k] + 2.0 * a_lim_[k] * lk));
    }
    for (std::size_t k = n; k-- > 0;) {
        const double lk = segs_[k].length;
        v_j_[k] = std::min(v_j_[k], std::sqrt(v_j_[k + 1] * v_j_[k + 1] + 2.0 * a_lim_[k] * lk));
    }

    seg_durs_.reserve(n);
    seg_starts_.reserve(n);
    Pose2D curr{path.start.x, path.start.y, mod2pi(path.start.theta)};
    total_duration_ = 0.0;
    for (std::size_t k = 0; k < n; ++k) {
        seg_starts_.push_back(curr);
        const auto res = trapezoid_profile(
            segs_[k].length, 0.0, v_j_[k], v_j_[k + 1], v_lim_[k], a_lim_[k]
        );
        seg_durs_.push_back(res.total_duration);
        total_duration_ += res.total_duration;
        curr = advance_dubins_pose(curr, segs_[k].kind, segs_[k].length, radii_[k]);
    }
}

DubinsTimeProfile::Sample DubinsTimeProfile::evaluate(double t) const {
    const Pose2D goal_pose{path_.goal.x, path_.goal.y, mod2pi(path_.goal.theta)};
    if (segs_.empty() || total_duration_ <= 1e-12) {
        return {goal_pose, 0.0, 0.0};
    }

    const double t_clamped = clamp_val(t, 0.0, total_duration_);
    if (t_clamped >= total_duration_ - 1e-12) {
        return {goal_pose, 0.0, 0.0};
    }

    double t_acc = 0.0;
    for (std::size_t k = 0; k < segs_.size(); ++k) {
        const double dur = seg_durs_[k];
        if (t_clamped <= t_acc + dur + 1e-12 || k + 1 == segs_.size()) {
            const auto res = trapezoid_profile(
                segs_[k].length,
                t_clamped - t_acc,
                v_j_[k],
                v_j_[k + 1],
                v_lim_[k],
                a_lim_[k]
            );
            const Pose2D pose = advance_dubins_pose(
                seg_starts_[k], segs_[k].kind, res.position, radii_[k]
            );
            const double omega = kappas_[k] * res.velocity;
            return {pose, res.velocity, omega};
        }
        t_acc += dur;
    }

    return {goal_pose, 0.0, 0.0};
}

DubinsPath dubins_shortest_path(
    const Pose2D& start,
    const Pose2D& goal,
    double turning_radius
) {
    if (turning_radius <= 0.0) {
        throw std::invalid_argument("Le rayon de braquage doit etre strictement positif.");
    }

    const double dx = goal.x - start.x;
    const double dy = goal.y - start.y;
    const double dist = std::hypot(dx, dy);
    if (dist < 1e-12 && std::abs(angle_diff(goal.theta, start.theta)) < 1e-9) {
        return DubinsPath{start, goal, turning_radius, {}};
    }

    const double d = dist / turning_radius;
    const double phi = (dist > 0.0) ? std::atan2(dy, dx) : 0.0;
    const double alpha = mod2pi(start.theta - phi);
    const double beta = mod2pi(goal.theta - phi);

    double best_len = std::numeric_limits<double>::infinity();
    std::optional<std::vector<DubinsSegment>> best_segs;

    for (const auto& word : kDubinsWords) {
        const auto res = word.solver(alpha, beta, d);
        if (!res.has_value()) {
            continue;
        }
        const std::array<double, 3> lengths = {
            (*res)[0] * turning_radius,
            (*res)[1] * turning_radius,
            (*res)[2] * turning_radius
        };
        const double total = lengths[0] + lengths[1] + lengths[2];
        if (total >= best_len) {
            continue;
        }

        Pose2D cur = start;
        for (int i = 0; i < 3; ++i) {
            cur = advance_dubins_pose(cur, word.kinds[i], lengths[i], turning_radius);
        }
        const double pos_err = std::hypot(cur.x - goal.x, cur.y - goal.y);
        const double ang_err = std::abs(angle_diff(cur.theta, goal.theta));
        if (pos_err <= 1e-4 && ang_err <= 1e-3) {
            best_len = total;
            std::vector<DubinsSegment> segs;
            for (int i = 0; i < 3; ++i) {
                if (lengths[i] > 1e-12) {
                    segs.emplace_back(word.kinds[i], lengths[i], std::nullopt);
                }
            }
            best_segs = std::move(segs);
        }
    }

    if (!best_segs.has_value()) {
        throw std::runtime_error("Aucune courbe de Dubins valide trouvee entre start et goal.");
    }
    return DubinsPath{start, goal, turning_radius, std::move(*best_segs)};
}

CollisionChecker2D::Polygon2D::Polygon2D(const Surface& surf) {
    const std::size_t n = surf.vertices.size();
    pts.reserve(n);
    for (const auto& v : surf.vertices) {
        pts.emplace_back(to_double(v.x), to_double(v.y));
    }
    edges.reserve(n);
    min_x = max_x = pts[0].first;
    min_y = max_y = pts[0].second;
    for (std::size_t i = 0; i < n; ++i) {
        const auto& p = pts[i];
        const auto& q = pts[(i + 1) % n];
        edges.push_back(Edge{p.first, p.second, q.first, q.second});
        min_x = std::min(min_x, p.first);
        max_x = std::max(max_x, p.first);
        min_y = std::min(min_y, p.second);
        max_y = std::max(max_y, p.second);
    }
}

CollisionChecker2D::CollisionChecker2D(const Map2D& carte)
    : z0_(carte.dimension.origin.z), dim_(carte.dimension) {
    if (carte.dimension.normal.x != 0 || carte.dimension.normal.y != 0) {
        throw std::invalid_argument(
            "path_find_dubins / path_find_diff requierent une carte horizontale (normale colineaire a Z)."
        );
    }
    obstacles_.reserve(carte.obstacles.size());
    for (const auto& obs : carte.obstacles) {
        obstacles_.emplace_back(obs);
    }
}

bool CollisionChecker2D::point_on_segment(
    double px,
    double py,
    double ax,
    double ay,
    double bx,
    double by
) {
    const double dx = bx - ax;
    const double dy = by - ay;
    const double len_sq = dx * dx + dy * dy;
    if (len_sq == 0.0) {
        return std::hypot(px - ax, py - ay) <= 1e-9;
    }
    double t = ((px - ax) * dx + (py - ay) * dy) / len_sq;
    if (t < -1e-9 || t > 1.0 + 1e-9) {
        return false;
    }
    t = clamp_val(t, 0.0, 1.0);
    const double proj_x = ax + t * dx;
    const double proj_y = ay + t * dy;
    return std::hypot(px - proj_x, py - proj_y) <= 1e-9;
}

Location CollisionChecker2D::locate(double px, double py, const Polygon2D& poly) {
    if (px < poly.min_x - 1e-9 || px > poly.max_x + 1e-9 ||
        py < poly.min_y - 1e-9 || py > poly.max_y + 1e-9) {
        return Location::EXTERIOR;
    }
    for (const auto& e : poly.edges) {
        if (point_on_segment(px, py, e.ax, e.ay, e.bx, e.by)) {
            return Location::BOUNDARY;
        }
    }
    bool inside = false;
    for (const auto& e : poly.edges) {
        if ((e.ay > py) != (e.by > py)) {
            const double x_int = (e.bx - e.ax) * (py - e.ay) / (e.by - e.ay) + e.ax;
            if (px < x_int) {
                inside = !inside;
            }
        }
    }
    return inside ? Location::INTERIOR : Location::EXTERIOR;
}

bool CollisionChecker2D::point_valid(double x, double y) const {
    if (locate(x, y, dim_) == Location::EXTERIOR) {
        return false;
    }
    for (const auto& obs : obstacles_) {
        if (locate(x, y, obs) == Location::INTERIOR) {
            return false;
        }
    }
    return true;
}

bool CollisionChecker2D::segment_valid(double x0, double y0, double x1, double y1) const {
    if (!point_valid(x0, y0) || !point_valid(x1, y1)) {
        return false;
    }

    const double dx1 = x1 - x0;
    const double dy1 = y1 - y0;
    if (dx1 == 0.0 && dy1 == 0.0) {
        return true;
    }

    const double s_min_x = std::min(x0, x1) - 1e-9;
    const double s_max_x = std::max(x0, x1) + 1e-9;
    const double s_min_y = std::min(y0, y1) - 1e-9;
    const double s_max_y = std::max(y0, y1) + 1e-9;

    std::vector<double> ts = {0.0, 1.0};
    std::vector<const Polygon2D*> polys;
    polys.push_back(&dim_);
    for (const auto& obs : obstacles_) {
        if (!(s_max_x < obs.min_x || s_min_x > obs.max_x ||
              s_max_y < obs.min_y || s_min_y > obs.max_y)) {
            polys.push_back(&obs);
        }
    }

    for (const Polygon2D* poly : polys) {
        for (const auto& e : poly->edges) {
            if (std::max(e.ax, e.bx) < s_min_x || std::min(e.ax, e.bx) > s_max_x ||
                std::max(e.ay, e.by) < s_min_y || std::min(e.ay, e.by) > s_max_y) {
                continue;
            }
            const double dx2 = e.bx - e.ax;
            const double dy2 = e.by - e.ay;
            const double denom = dx1 * dy2 - dy1 * dx2;
            const double wx = e.ax - x0;
            const double wy = e.ay - y0;
            if (std::abs(denom) > 1e-12) {
                const double t = (wx * dy2 - wy * dx2) / denom;
                const double u = (wx * dy1 - wy * dx1) / denom;
                if (1e-9 < t && t < 1.0 - 1e-9 && -1e-9 <= u && u <= 1.0 + 1e-9) {
                    ts.push_back(t);
                }
            } else if (std::abs(wx * dy1 - wy * dx1) <= 1e-9 * std::hypot(dx1, dy1)) {
                double tc = 0.0;
                double te = 0.0;
                if (std::abs(dx1) >= std::abs(dy1)) {
                    tc = (e.ax - x0) / dx1;
                    te = (e.bx - x0) / dx1;
                } else {
                    tc = (e.ay - y0) / dy1;
                    te = (e.by - y0) / dy1;
                }
                if (1e-9 < tc && tc < 1.0 - 1e-9) {
                    ts.push_back(tc);
                }
                if (1e-9 < te && te < 1.0 - 1e-9) {
                    ts.push_back(te);
                }
            }
        }
    }

    std::sort(ts.begin(), ts.end());
    for (std::size_t i = 0; i + 1 < ts.size(); ++i) {
        if (ts[i + 1] - ts[i] <= 1e-10) {
            continue;
        }
        const double tm = 0.5 * (ts[i] + ts[i + 1]);
        const double mx = x0 + tm * dx1;
        const double my = y0 + tm * dy1;
        const Location dim_loc = locate(mx, my, dim_);
        if (dim_loc == Location::EXTERIOR) {
            return false;
        }
        for (std::size_t j = 1; j < polys.size(); ++j) {
            const Location obs_loc = locate(mx, my, *polys[j]);
            if (obs_loc == Location::INTERIOR) {
                return false;
            }
            if (obs_loc == Location::BOUNDARY && dim_loc == Location::BOUNDARY) {
                return false;
            }
        }
    }
    return true;
}

bool CollisionChecker2D::curve_valid(
    const Pose2D& start,
    const std::vector<DubinsSegment>& segments,
    double turning_radius,
    double sample_step
) const {
    Pose2D curr = start;
    for (const auto& seg : segments) {
        if (seg.length <= 1e-12) {
            continue;
        }
        const double r = seg_radius(seg, turning_radius);
        if (seg.kind == 'S') {
            const Pose2D nxt = advance_dubins_pose(curr, 'S', seg.length, r);
            if (!segment_valid(curr.x, curr.y, nxt.x, nxt.y)) {
                return false;
            }
            curr = nxt;
            continue;
        }
        const double arc_step = std::min(sample_step, r * 0.20);
        const int n_steps = std::max(1, static_cast<int>(std::ceil(seg.length / arc_step)));
        const double ds = seg.length / n_steps;
        for (int k = 0; k < n_steps; ++k) {
            const Pose2D nxt = advance_dubins_pose(curr, seg.kind, ds, r);
            if (!segment_valid(curr.x, curr.y, nxt.x, nxt.y)) {
                return false;
            }
            curr = nxt;
        }
    }
    return true;
}

namespace {

std::optional<DubinsPath> path_find_dubins_impl(
    const Map2D& carte,
    double sx,
    double sy,
    std::optional<double> pose_start_theta,
    double gx,
    double gy,
    std::optional<double> pose_goal_theta,
    bool free_goal_heading,
    const DubinsOptions& opts
) {
    if (opts.turning_radius <= 0.0) {
        throw std::invalid_argument("turning_radius doit etre strictement positif.");
    }
    if (opts.n_headings < 4) {
        throw std::invalid_argument("n_headings doit etre au moins 4.");
    }

    const CollisionChecker2D checker(carte);
    if (!checker.point_valid(sx, sy) || !checker.point_valid(gx, gy)) {
        return std::nullopt;
    }

    const Vec3 s_vec(
        limit_denominator(to_fraction(sx), 1000000LL),
        limit_denominator(to_fraction(sy), 1000000LL),
        checker.z0()
    );
    const Vec3 g_vec(
        limit_denominator(to_fraction(gx), 1000000LL),
        limit_denominator(to_fraction(gy), 1000000LL),
        checker.z0()
    );

    std::optional<std::vector<Vec3>> vis_path;
    bool exact_valid = carte.dimension.is_in(s_vec) && carte.dimension.is_in(g_vec);
    if (exact_valid) {
        for (const auto& o : carte.obstacles) {
            if (o.locate(s_vec) == Location::INTERIOR || o.locate(g_vec) == Location::INTERIOR) {
                exact_valid = false;
                break;
            }
        }
    }
    if (exact_valid) {
        vis_path = path_find(carte, s_vec, g_vec);
        if (!vis_path.has_value()) {
            return std::nullopt;
        }
    }

    std::optional<double> vis_start_th;
    std::optional<double> vis_goal_th;
    if (vis_path.has_value() && vis_path->size() >= 2) {
        vis_start_th = std::atan2(
            to_double((*vis_path)[1].y - (*vis_path)[0].y),
            to_double((*vis_path)[1].x - (*vis_path)[0].x)
        );
        const std::size_t n = vis_path->size();
        vis_goal_th = std::atan2(
            to_double((*vis_path)[n - 1].y - (*vis_path)[n - 2].y),
            to_double((*vis_path)[n - 1].x - (*vis_path)[n - 2].x)
        );
    }

    const double default_th = (gx != sx || gy != sy) ? std::atan2(gy - sy, gx - sx) : 0.0;
    double resolved_s_th = default_th;
    if (opts.start_theta.has_value()) {
        resolved_s_th = *opts.start_theta;
    } else if (pose_start_theta.has_value()) {
        resolved_s_th = *pose_start_theta;
    } else if (vis_start_th.has_value()) {
        resolved_s_th = *vis_start_th;
    }
    const Pose2D start_pose{sx, sy, mod2pi(resolved_s_th)};

    std::vector<double> goal_thetas;
    if (!free_goal_heading) {
        const double fixed_th = opts.goal_theta.has_value()
                                    ? *opts.goal_theta
                                    : pose_goal_theta.value_or(default_th);
        goal_thetas.push_back(mod2pi(fixed_th));
    } else {
        std::vector<double> raw_angles;
        if (vis_goal_th.has_value()) {
            raw_angles.push_back(*vis_goal_th);
        }
        raw_angles.push_back(default_th);
        for (int k = 0; k < 8; ++k) {
            raw_angles.push_back(kTwoPi * k / 8.0);
        }
        goal_thetas = dedup_angles(raw_angles, 0.05);
    }

    if (std::hypot(gx - sx, gy - sy) < 1e-12) {
        if (free_goal_heading) {
            return DubinsPath{start_pose, start_pose, opts.turning_radius, {}};
        }
        const Pose2D target_pose{gx, gy, goal_thetas[0]};
        if (std::abs(angle_diff(target_pose.theta, start_pose.theta)) < 1e-9) {
            return DubinsPath{start_pose, target_pose, opts.turning_radius, {}};
        }
    }

    const double map_diag = std::hypot(
        checker.max_x() - checker.min_x(),
        checker.max_y() - checker.min_y()
    );
    const double res1 = opts.xy_resolution.has_value()
                            ? *opts.xy_resolution
                            : std::max({opts.turning_radius * 0.75, map_diag / 40.0, 1e-3});

    const double dtheta_bin = kTwoPi / static_cast<double>(opts.n_headings);
    double step1 = 0.0;
    if (opts.step_length.has_value()) {
        step1 = *opts.step_length;
    } else {
        step1 = std::max(res1 * 1.45, opts.turning_radius * dtheta_bin * 1.05);
        const double max_step = std::max(3.0 * opts.turning_radius * (kPi / 3.0), map_diag / 20.0);
        step1 = std::min(step1, max_step);
    }

    const double col1 = opts.collision_step.has_value()
                            ? *opts.collision_step
                            : std::max(0.012, std::min(opts.turning_radius * 0.25, step1 * 0.35));

    const auto direct = best_valid_shot(
        start_pose, gx, gy, goal_thetas, free_goal_heading, opts.turning_radius, checker, col1
    );
    if (direct.has_value()) {
        return direct;
    }

    const double grid_res = clamp_val(map_diag / 80.0, 0.04, 0.25);
    const HolonomicHeuristic2D holonomic(checker, sx, sy, gx, gy, grid_res);
    const bool use_holonomic = !std::isinf(holonomic.h_2d(sx, sy));

    // Passe 1 : resolution standard rapide multi-rayons
    const auto path1 = run_hybrid_astar(
        checker,
        holonomic,
        use_holonomic,
        start_pose,
        gx,
        gy,
        goal_thetas,
        free_goal_heading,
        opts.turning_radius,
        res1,
        opts.n_headings,
        step1,
        col1,
        opts.max_iterations
    );
    if (path1.has_value()) {
        return shortcut_dubins_path(*path1, checker, col1);
    }

    // Passe 2 : repli haute resolution pour passages tres etroits
    if (!opts.xy_resolution.has_value() && !opts.step_length.has_value()) {
        const int fine_headings = std::max(opts.n_headings, 24);
        const double fine_step = std::min(
            opts.turning_radius * (kPi / 7.5),
            std::max(map_diag / 55.0, 0.04)
        );
        const double fine_xy = fine_step / 1.45;
        const double fine_col = opts.collision_step.has_value()
                                    ? *opts.collision_step
                                    : std::max(0.01, std::min(opts.turning_radius * 0.15, fine_step * 0.3));
        const int fine_iter = std::max(opts.max_iterations, 25000);
        const auto path2 = run_hybrid_astar(
            checker,
            holonomic,
            use_holonomic,
            start_pose,
            gx,
            gy,
            goal_thetas,
            free_goal_heading,
            opts.turning_radius,
            fine_xy,
            fine_headings,
            fine_step,
            fine_col,
            fine_iter
        );
        if (path2.has_value()) {
            return shortcut_dubins_path(*path2, checker, fine_col);
        }
    }

    return std::nullopt;
}

}  // namespace

std::optional<DubinsPath> path_find_dubins(
    const Map2D& carte,
    const Pose2D& start,
    const Pose2D& goal,
    const DubinsOptions& opts,
    bool free_goal_heading
) {
    return path_find_dubins_impl(
        carte,
        start.x,
        start.y,
        start.theta,
        goal.x,
        goal.y,
        goal.theta,
        free_goal_heading,
        opts
    );
}

std::optional<DubinsPath> path_find_dubins(
    const Map2D& carte,
    const Vec3& start,
    const Vec3& goal,
    const DubinsOptions& opts
) {
    return path_find_dubins_impl(
        carte,
        to_double(start.x),
        to_double(start.y),
        std::nullopt,
        to_double(goal.x),
        to_double(goal.y),
        opts.goal_theta,
        !opts.goal_theta.has_value(),
        opts
    );
}

}  // namespace nantrobot
