#include "nantrobot_pathfinding/path_finding_diff.hpp"

#include "nantrobot_pathfinding/path_finding.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace nantrobot {

namespace {

inline double clamp_val(double val, double low, double high) {
    return std::max(low, std::min(high, val));
}

inline double dir_heading(double th, int dir) {
    return (dir == 1) ? th : mod2pi(th + kPi);
}

std::vector<std::pair<double, double>> simplify_polyline(
    const std::vector<std::pair<double, double>>& raw_pts
) {
    std::vector<std::pair<double, double>> dedup;
    for (const auto& [x, y] : raw_pts) {
        if (dedup.empty() || std::hypot(x - dedup.back().first, y - dedup.back().second) > 1e-9) {
            dedup.emplace_back(x, y);
        }
    }
    if (dedup.size() <= 2) {
        return dedup;
    }

    std::vector<std::pair<double, double>> out;
    out.push_back(dedup.front());
    for (std::size_t i = 1; i + 1 < dedup.size(); ++i) {
        const auto [ax, ay] = out.back();
        const auto [bx, by] = dedup[i];
        const auto [cx, cy] = dedup[i + 1];
        const double d1 = std::hypot(bx - ax, by - ay);
        const double d2 = std::hypot(cx - bx, cy - by);
        if (d1 <= 1e-9 || d2 <= 1e-9) {
            continue;
        }
        const double u1x = (bx - ax) / d1;
        const double u1y = (by - ay) / d1;
        const double u2x = (cx - bx) / d2;
        const double u2y = (cy - by) / d2;
        if (std::abs(u1x * u2y - u1y * u2x) < 1e-6 && (u1x * u2x + u1y * u2y) > 0.0) {
            continue;
        }
        out.emplace_back(bx, by);
    }
    out.push_back(dedup.back());
    return out;
}

double chain_duration(
    const std::vector<DiffSegment>& segs,
    double wheelbase,
    double v_max,
    double a_max,
    double omega_max,
    double alpha_max
) {
    DiffDrivePath dummy{Pose2D{0.0, 0.0, 0.0}, Pose2D{0.0, 0.0, 0.0}, wheelbase, segs};
    return DiffDriveTimeProfile(dummy, v_max, a_max, omega_max, alpha_max).total_duration();
}

}  // namespace

DiffSegment::DiffSegment(
    char kind_,
    double length_,
    std::optional<double> radius_,
    int direction_,
    double angle_
)
    : kind(kind_),
      length(length_),
      radius(radius_),
      direction(direction_),
      angle(angle_) {
    if (kind != 'S' && kind != 'L' && kind != 'R' && kind != 'P') {
        throw std::invalid_argument(std::string("Type de segment differentiel invalide : ") + kind);
    }
    if (length < 0.0) {
        throw std::invalid_argument("Longueur negative dans DiffSegment.");
    }
    if (direction != 1 && direction != -1) {
        throw std::invalid_argument("Direction invalide (attendu 1 ou -1) dans DiffSegment.");
    }
    if ((kind == 'L' || kind == 'R') && (!radius.has_value() || *radius <= 0.0)) {
        throw std::invalid_argument("Rayon requis (> 0) pour un arc L/R dans DiffSegment.");
    }
}

Pose2D advance_diff_pose(
    const Pose2D& pose,
    char kind,
    double amount,
    std::optional<double> radius,
    int direction
) {
    if (kind == 'P') {
        return Pose2D{pose.x, pose.y, mod2pi(pose.theta + amount)};
    }
    if (amount == 0.0) {
        return Pose2D{pose.x, pose.y, mod2pi(pose.theta)};
    }

    const double psi = (direction == 1) ? pose.theta : mod2pi(pose.theta + kPi);
    if (kind == 'S') {
        return Pose2D{
            pose.x + amount * std::cos(psi),
            pose.y + amount * std::sin(psi),
            mod2pi(pose.theta)
        };
    }
    if (!radius.has_value() || *radius <= 0.0) {
        throw std::invalid_argument("Rayon invalide pour un arc differentiel.");
    }
    const double r = *radius;
    const double dth = amount / r;
    if (kind == 'L') {
        const double new_psi = psi + dth;
        return Pose2D{
            pose.x + r * (std::sin(new_psi) - std::sin(psi)),
            pose.y - r * (std::cos(new_psi) - std::cos(psi)),
            mod2pi(pose.theta + dth)
        };
    }
    if (kind == 'R') {
        const double new_psi = psi - dth;
        return Pose2D{
            pose.x - r * (std::sin(new_psi) - std::sin(psi)),
            pose.y + r * (std::cos(new_psi) - std::cos(psi)),
            mod2pi(pose.theta - dth)
        };
    }
    throw std::invalid_argument(std::string("Type de segment differentiel invalide : ") + kind);
}

double DiffDrivePath::length() const {
    double total = 0.0;
    for (const auto& seg : segments) {
        total += seg.length;
    }
    return total;
}

std::vector<Pose2D> DiffDrivePath::sample(double step) const {
    if (step <= 0.0) {
        throw std::invalid_argument("Le pas d'echantillonnage doit etre strictement positif.");
    }
    std::vector<Pose2D> poses;
    poses.push_back(Pose2D{start.x, start.y, mod2pi(start.theta)});
    Pose2D curr = poses.front();

    for (const auto& seg : segments) {
        if (seg.kind == 'P') {
            if (std::abs(seg.angle) > 1e-9) {
                curr = advance_diff_pose(curr, 'P', seg.angle);
                poses.push_back(curr);
            }
            continue;
        }
        if (seg.length <= 1e-12) {
            continue;
        }
        const double seg_step = (seg.kind == 'S') ? step : std::min(step, (*seg.radius) * 0.18);
        const int n_steps = std::max(1, static_cast<int>(std::ceil(seg.length / seg_step)));
        const double ds = seg.length / n_steps;
        for (int k = 0; k < n_steps; ++k) {
            curr = advance_diff_pose(curr, seg.kind, ds, seg.radius, seg.direction);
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

std::vector<Vec3> DiffDrivePath::to_vec3_list(double step, const Fraction& z) const {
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

std::vector<std::pair<int, std::vector<Pose2D>>> DiffDrivePath::polylines_by_direction(
    double step
) const {
    std::vector<std::pair<int, std::vector<Pose2D>>> groups;
    Pose2D curr{start.x, start.y, mod2pi(start.theta)};

    for (const auto& seg : segments) {
        if (seg.kind == 'P') {
            if (std::abs(seg.angle) > 1e-9) {
                curr = advance_diff_pose(curr, 'P', seg.angle);
            }
            continue;
        }
        if (seg.length <= 1e-12) {
            continue;
        }
        const double seg_step =
            (seg.kind == 'S') ? step : std::min(step, seg.radius.value_or(step) * 0.18);
        const int n_steps = std::max(1, static_cast<int>(std::ceil(seg.length / seg_step)));
        const double ds = seg.length / n_steps;
        if (groups.empty() || groups.back().first != seg.direction) {
            groups.emplace_back(seg.direction, std::vector<Pose2D>{curr});
        }
        auto& pts = groups.back().second;
        for (int k = 0; k < n_steps; ++k) {
            curr = advance_diff_pose(curr, seg.kind, ds, seg.radius, seg.direction);
            pts.push_back(curr);
        }
    }
    return groups;
}

DiffDriveTimeProfile::DiffDriveTimeProfile(
    const DiffDrivePath& path,
    double v_max,
    double a_max,
    double omega_max,
    double alpha_max
)
    : path_(path), wheelbase_(path.wheelbase) {
    if (path.wheelbase <= 0.0) {
        throw std::invalid_argument("L'empattement (wheelbase) doit etre > 0.");
    }
    if (v_max <= 0.0 || a_max <= 0.0 || omega_max <= 0.0 || alpha_max <= 0.0) {
        throw std::invalid_argument(
            "Toutes les limites cinematiques (v, a, omega, alpha) doivent etre > 0."
        );
    }

    const double B = path.wheelbase;
    for (const auto& seg : path.segments) {
        if ((seg.kind == 'P' && std::abs(seg.angle) > 1e-9) ||
            (seg.kind != 'P' && seg.length > 1e-12)) {
            segs_.push_back(seg);
        }
    }

    const std::size_t n = segs_.size();
    if (n == 0) {
        v_j_ = {0.0};
        total_duration_ = 0.0;
        return;
    }

    v_lim_.reserve(n);
    a_lim_.reserve(n);
    kappas_.reserve(n);
    for (const auto& seg : segs_) {
        if (seg.kind == 'P') {
            v_lim_.push_back(std::min(omega_max, 2.0 * v_max / B));
            a_lim_.push_back(std::min(alpha_max, 2.0 * a_max / B));
            kappas_.push_back(0.0);
        } else if (seg.kind == 'S') {
            v_lim_.push_back(v_max);
            a_lim_.push_back(a_max);
            kappas_.push_back(0.0);
        } else {
            const double r = *seg.radius;
            const double factor = 1.0 + B / (2.0 * r);
            v_lim_.push_back(std::min(v_max / factor, omega_max * r));
            a_lim_.push_back(std::min(a_max / factor, alpha_max * r));
            kappas_.push_back((seg.kind == 'L') ? (1.0 / r) : (-1.0 / r));
        }
    }

    v_j_.assign(n + 1, 0.0);
    for (std::size_t j = 1; j < n; ++j) {
        const auto& s_prev = segs_[j - 1];
        const auto& s_next = segs_[j];
        if (s_prev.kind == 'P' || s_next.kind == 'P') {
            v_j_[j] = 0.0;
        } else if (s_prev.direction != s_next.direction) {
            v_j_[j] = 0.0;
        } else {
            const double kp = kappas_[j - 1];
            const double kn = kappas_[j];
            if (kp * kn < 0.0) {
                v_j_[j] = 0.0;
            } else if (std::abs(kn - kp) > 1e-9) {
                v_j_[j] = std::min({
                    v_lim_[j - 1],
                    v_lim_[j],
                    alpha_max * 0.15 / std::abs(kn - kp)
                });
            } else {
                v_j_[j] = std::min(v_lim_[j - 1], v_lim_[j]);
            }
        }
    }

    for (std::size_t k = 0; k < n; ++k) {
        if (segs_[k].kind == 'P') {
            continue;
        }
        const double lk = segs_[k].length;
        v_j_[k + 1] = std::min(v_j_[k + 1], std::sqrt(v_j_[k] * v_j_[k] + 2.0 * a_lim_[k] * lk));
    }
    for (std::size_t k = n; k-- > 0;) {
        if (segs_[k].kind == 'P') {
            continue;
        }
        const double lk = segs_[k].length;
        v_j_[k] = std::min(v_j_[k], std::sqrt(v_j_[k + 1] * v_j_[k + 1] + 2.0 * a_lim_[k] * lk));
    }

    seg_durs_.reserve(n);
    seg_starts_.reserve(n);
    Pose2D curr{path.start.x, path.start.y, mod2pi(path.start.theta)};
    total_duration_ = 0.0;
    for (std::size_t k = 0; k < n; ++k) {
        seg_starts_.push_back(curr);
        const auto& seg = segs_[k];
        if (seg.kind == 'P') {
            const auto res = trapezoid_profile(
                std::abs(seg.angle), 0.0, 0.0, 0.0, v_lim_[k], a_lim_[k]
            );
            seg_durs_.push_back(res.total_duration);
            total_duration_ += res.total_duration;
            curr = advance_diff_pose(curr, 'P', seg.angle);
        } else {
            const auto res = trapezoid_profile(
                seg.length, 0.0, v_j_[k], v_j_[k + 1], v_lim_[k], a_lim_[k]
            );
            seg_durs_.push_back(res.total_duration);
            total_duration_ += res.total_duration;
            curr = advance_diff_pose(curr, seg.kind, seg.length, seg.radius, seg.direction);
        }
    }
}

DiffDriveTimeProfile::Sample DiffDriveTimeProfile::evaluate(double t) const {
    const Pose2D goal_pose{path_.goal.x, path_.goal.y, mod2pi(path_.goal.theta)};
    if (segs_.empty() || total_duration_ <= 1e-12) {
        return {goal_pose, 0.0, 0.0, 0.0, 0.0};
    }

    const double t_clamped = clamp_val(t, 0.0, total_duration_);
    if (t_clamped >= total_duration_ - 1e-12) {
        return {goal_pose, 0.0, 0.0, 0.0, 0.0};
    }

    const double B = wheelbase_;
    double t_acc = 0.0;
    for (std::size_t k = 0; k < segs_.size(); ++k) {
        const double dur = seg_durs_[k];
        if (t_clamped <= t_acc + dur + 1e-12 || k + 1 == segs_.size()) {
            const double t_loc = t_clamped - t_acc;
            const auto& seg = segs_[k];
            if (seg.kind == 'P') {
                const auto res = trapezoid_profile(
                    std::abs(seg.angle), t_loc, 0.0, 0.0, v_lim_[k], a_lim_[k]
                );
                const double sign = (seg.angle >= 0.0) ? 1.0 : -1.0;
                const double omega = sign * res.velocity;
                const Pose2D pose = advance_diff_pose(seg_starts_[k], 'P', sign * res.position);
                return {pose, 0.0, omega, -0.5 * B * omega, 0.5 * B * omega};
            }

            const auto res = trapezoid_profile(
                seg.length, t_loc, v_j_[k], v_j_[k + 1], v_lim_[k], a_lim_[k]
            );
            const Pose2D pose = advance_diff_pose(
                seg_starts_[k], seg.kind, res.position, seg.radius, seg.direction
            );
            const double v_signed = static_cast<double>(seg.direction) * res.velocity;
            const double omega = kappas_[k] * res.velocity;
            const double v_left = v_signed - 0.5 * B * omega;
            const double v_right = v_signed + 0.5 * B * omega;
            return {pose, v_signed, omega, v_left, v_right};
        }
        t_acc += dur;
    }

    return {goal_pose, 0.0, 0.0, 0.0, 0.0};
}

std::optional<DiffDrivePath> path_find_diff(
    const Map2D& carte,
    const Pose2D& start,
    const Pose2D& goal,
    const DiffDriveOptions& opts,
    bool free_goal_heading
) {
    if (opts.wheelbase <= 0.0) {
        throw std::invalid_argument("wheelbase doit etre strictement positif.");
    }
    if (opts.preferred_radius <= 0.0) {
        throw std::invalid_argument("preferred_radius doit etre strictement positif.");
    }

    const double sx = start.x;
    const double sy = start.y;
    const double gx = goal.x;
    const double gy = goal.y;

    const CollisionChecker2D checker(carte);
    if (!checker.point_valid(sx, sy) || !checker.point_valid(gx, gy)) {
        return std::nullopt;
    }

    const double default_th = (gx != sx || gy != sy) ? std::atan2(gy - sy, gx - sx) : 0.0;
    const double s_th = opts.start_theta.has_value() ? *opts.start_theta : start.theta;
    const Pose2D start_pose{sx, sy, mod2pi(s_th)};
    const std::optional<double> fixed_goal_th =
        free_goal_heading
            ? std::nullopt
            : std::optional<double>(mod2pi(opts.goal_theta.has_value() ? *opts.goal_theta : goal.theta));

    if (std::hypot(gx - sx, gy - sy) < 1e-12) {
        if (!fixed_goal_th.has_value() || std::abs(angle_diff(*fixed_goal_th, start_pose.theta)) < 1e-9) {
            return DiffDrivePath{start_pose, start_pose, opts.wheelbase, {}};
        }
        const double dth = angle_diff(*fixed_goal_th, start_pose.theta);
        const Pose2D goal_pose{gx, gy, *fixed_goal_th};
        return DiffDrivePath{
            start_pose,
            goal_pose,
            opts.wheelbase,
            {DiffSegment('P', 0.0, std::nullopt, 1, dth)}
        };
    }
    (void)default_th;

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

    const auto vis_path = path_find(carte, s_vec, g_vec);
    if (!vis_path.has_value()) {
        return std::nullopt;
    }

    std::vector<std::pair<double, double>> raw_pts;
    raw_pts.reserve(vis_path->size());
    for (const auto& v : *vis_path) {
        raw_pts.emplace_back(to_double(v.x), to_double(v.y));
    }
    const auto pts = simplify_polyline(raw_pts);
    if (pts.size() < 2) {
        return DiffDrivePath{start_pose, start_pose, opts.wheelbase, {}};
    }

    // 1. Decalage vers l'exterieur des sommets interieurs pour degager les coins
    auto shifted = pts;
    const std::array<double, 6> offsets = {
        opts.preferred_radius * 0.45,
        opts.preferred_radius * 0.25,
        opts.preferred_radius * 0.12,
        0.05,
        0.02,
        0.0
    };
    for (std::size_t i = 1; i + 1 < shifted.size(); ++i) {
        const auto [px, py] = shifted[i - 1];
        const auto [cx, cy] = shifted[i];
        const auto [nx, ny] = shifted[i + 1];
        const double d1 = std::hypot(cx - px, cy - py);
        const double d2 = std::hypot(nx - cx, ny - cy);
        if (d1 <= 1e-9 || d2 <= 1e-9) {
            continue;
        }
        const double u1x = (cx - px) / d1;
        const double u1y = (cy - py) / d1;
        const double u2x = (nx - cx) / d2;
        const double u2y = (ny - cy) / d2;
        const double bx = u2x - u1x;
        const double by = u2y - u1y;
        const double bn = std::hypot(bx, by);
        if (bn <= 1e-6) {
            continue;
        }
        const double ox = -bx / bn;
        const double oy = -by / bn;
        for (double off : offsets) {
            if (off <= 0.0) {
                break;
            }
            const double qx = cx + off * ox;
            const double qy = cy + off * oy;
            if (checker.point_valid(qx, qy) &&
                checker.segment_valid(px, py, qx, qy) &&
                checker.segment_valid(qx, qy, nx, ny)) {
                shifted[i] = {qx, qy};
                break;
            }
        }
    }

    // 2. Arrondi des virages par arcs tangents sans collision
    struct Fillet {
        char kind{'L'};
        double r{0.0};
        double t_trim{0.0};
        double arc_len{0.0};
    };
    const std::size_t n_pts = shifted.size();
    std::vector<std::optional<Fillet>> fillets(n_pts);
    const std::array<double, 5> scales = {1.0, 0.7, 0.45, 0.25, 0.12};

    for (std::size_t i = 1; i + 1 < n_pts; ++i) {
        const auto [px, py] = shifted[i - 1];
        const auto [cx, cy] = shifted[i];
        const auto [nx, ny] = shifted[i + 1];
        const double l_in = std::hypot(cx - px, cy - py);
        const double l_out = std::hypot(nx - cx, ny - cy);
        if (l_in <= 1e-6 || l_out <= 1e-6) {
            continue;
        }
        const double th1 = std::atan2(cy - py, cx - px);
        const double th2 = std::atan2(ny - cy, nx - cx);
        const double dth_signed = angle_diff(th2, th1);
        const double phi = std::abs(dth_signed);
        if (phi <= 1e-3 || phi >= kPi - 1e-2) {
            continue;
        }
        const char kind = (dth_signed > 0.0) ? 'L' : 'R';
        const double tan_half = std::tan(phi * 0.5);
        const double r_max = std::min(
            0.45 * std::min(l_in, l_out) / tan_half,
            std::max(opts.preferred_radius * 2.0, 0.6)
        );
        const double u1x = (cx - px) / l_in;
        const double u1y = (cy - py) / l_in;
        for (double scale : scales) {
            const double r = r_max * scale;
            if (r < 0.02) {
                continue;
            }
            const double t_trim = r * tan_half;
            const double ax = cx - t_trim * u1x;
            const double ay = cy - t_trim * u1y;
            const double arc_len = r * phi;
            const double col_arc = std::min(0.02, r * 0.2);
            if (checker.curve_valid(
                    Pose2D{ax, ay, th1},
                    {DubinsSegment(kind, arc_len, r)},
                    r,
                    col_arc
                )) {
                fillets[i] = Fillet{kind, r, t_trim, arc_len};
                break;
            }
        }
    }

    // 3. Decoupage en chaines tangentes continues
    struct Chain {
        std::vector<DiffSegment> segs;
        double start_th{0.0};
        double end_th{0.0};
    };
    std::vector<Chain> chains;
    std::vector<DiffSegment> cur_segs;
    bool has_cur_start_th = false;
    double cur_start_th = 0.0;
    double cur_end_th = 0.0;

    for (std::size_t i = 0; i + 1 < n_pts; ++i) {
        const auto [px, py] = shifted[i];
        const auto [nx, ny] = shifted[i + 1];
        const double seg_len_full = std::hypot(nx - px, ny - py);
        const double seg_th = std::atan2(ny - py, nx - px);

        const double trim_start = fillets[i].has_value() ? fillets[i]->t_trim : 0.0;
        const double trim_end = fillets[i + 1].has_value() ? fillets[i + 1]->t_trim : 0.0;
        const double straight_len = seg_len_full - trim_start - trim_end;

        if (!has_cur_start_th) {
            cur_start_th = seg_th;
            has_cur_start_th = true;
        }
        if (straight_len > 1e-9) {
            cur_segs.emplace_back('S', straight_len, std::nullopt, 1, 0.0);
        }
        cur_end_th = seg_th;

        if (i + 2 < n_pts) {
            if (fillets[i + 1].has_value()) {
                const auto& f = *fillets[i + 1];
                cur_segs.emplace_back(f.kind, f.arc_len, f.r, 1, 0.0);
                const auto [nx2, ny2] = shifted[i + 2];
                cur_end_th = std::atan2(ny2 - ny, nx2 - nx);
            } else {
                if (!cur_segs.empty()) {
                    chains.push_back(Chain{std::move(cur_segs), cur_start_th, cur_end_th});
                }
                cur_segs.clear();
                has_cur_start_th = false;
            }
        }
    }
    if (!cur_segs.empty() && has_cur_start_th) {
        chains.push_back(Chain{std::move(cur_segs), cur_start_th, cur_end_th});
    }
    if (chains.empty()) {
        return DiffDrivePath{start_pose, start_pose, opts.wheelbase, {}};
    }

    // 4. Programmation dynamique temps-optimal sur les sens (+1 / -1)
    const double w_piv = std::min(opts.omega_max, 2.0 * opts.v_max / opts.wheelbase);
    const double a_piv = std::min(opts.alpha_max, 2.0 * opts.a_max / opts.wheelbase);
    auto piv_dur = [&](double th_a, double th_b) -> double {
        const double dth = std::abs(angle_diff(th_b, th_a));
        if (dth <= 1e-6) {
            return 0.0;
        }
        return trapezoid_profile(dth, 0.0, 0.0, 0.0, w_piv, a_piv).total_duration;
    };

    const std::size_t m = chains.size();
    constexpr std::array<int, 2> kDirs = {1, -1};
    std::vector<std::array<double, 2>> dp_cost(m);
    std::vector<std::array<int, 2>> dp_prev(m);
    std::vector<std::array<double, 2>> chain_durs(m);

    for (std::size_t c_idx = 0; c_idx < m; ++c_idx) {
        for (int di = 0; di < 2; ++di) {
            const int d = kDirs[di];
            std::vector<DiffSegment> d_segs;
            d_segs.reserve(chains[c_idx].segs.size());
            for (const auto& s : chains[c_idx].segs) {
                d_segs.emplace_back(s.kind, s.length, s.radius, d, 0.0);
            }
            chain_durs[c_idx][di] = chain_duration(
                d_segs, opts.wheelbase, opts.v_max, opts.a_max, opts.omega_max, opts.alpha_max
            );
        }
    }

    for (int di = 0; di < 2; ++di) {
        const double entry_th = dir_heading(chains[0].start_th, kDirs[di]);
        dp_cost[0][di] = piv_dur(start_pose.theta, entry_th) + chain_durs[0][di];
        dp_prev[0][di] = -1;
    }

    for (std::size_t c_idx = 1; c_idx < m; ++c_idx) {
        for (int di = 0; di < 2; ++di) {
            const double entry_th = dir_heading(chains[c_idx].start_th, kDirs[di]);
            double best_c = std::numeric_limits<double>::infinity();
            int best_pi = 0;
            for (int pi = 0; pi < 2; ++pi) {
                const double prev_exit_th = dir_heading(chains[c_idx - 1].end_th, kDirs[pi]);
                const double cand =
                    dp_cost[c_idx - 1][pi] + piv_dur(prev_exit_th, entry_th) + chain_durs[c_idx][di];
                if (cand < best_c) {
                    best_c = cand;
                    best_pi = pi;
                }
            }
            dp_cost[c_idx][di] = best_c;
            dp_prev[c_idx][di] = best_pi;
        }
    }

    double best_final_cost = std::numeric_limits<double>::infinity();
    int best_last_di = 0;
    for (int di = 0; di < 2; ++di) {
        const double end_th = dir_heading(chains.back().end_th, kDirs[di]);
        const double extra = fixed_goal_th.has_value() ? piv_dur(end_th, *fixed_goal_th) : 0.0;
        if (dp_cost.back()[di] + extra < best_final_cost) {
            best_final_cost = dp_cost.back()[di] + extra;
            best_last_di = di;
        }
    }

    std::vector<int> chosen_dirs(m, 1);
    int cur_di = best_last_di;
    for (std::size_t c_idx = m; c_idx-- > 0;) {
        chosen_dirs[c_idx] = kDirs[cur_di];
        cur_di = dp_prev[c_idx][cur_di];
    }

    // 5. Assemblage final avec segments de pivot sur place 'P'
    std::vector<DiffSegment> final_segs;
    double cur_th = start_pose.theta;
    for (std::size_t c_idx = 0; c_idx < m; ++c_idx) {
        const int d = chosen_dirs[c_idx];
        const double entry_th = dir_heading(chains[c_idx].start_th, d);
        const double dth = angle_diff(entry_th, cur_th);
        if (std::abs(dth) > 1e-6) {
            final_segs.emplace_back('P', 0.0, std::nullopt, 1, dth);
        }
        for (const auto& s : chains[c_idx].segs) {
            final_segs.emplace_back(s.kind, s.length, s.radius, d, 0.0);
        }
        cur_th = dir_heading(chains[c_idx].end_th, d);
    }

    if (fixed_goal_th.has_value()) {
        const double dth_end = angle_diff(*fixed_goal_th, cur_th);
        if (std::abs(dth_end) > 1e-6) {
            final_segs.emplace_back('P', 0.0, std::nullopt, 1, dth_end);
        }
        cur_th = *fixed_goal_th;
    }

    const Pose2D final_goal{gx, gy, mod2pi(cur_th)};
    return DiffDrivePath{start_pose, final_goal, opts.wheelbase, std::move(final_segs)};
}

std::optional<DiffDrivePath> path_find_diff(
    const Map2D& carte,
    const Vec3& start,
    const Vec3& goal,
    const DiffDriveOptions& opts
) {
    const double sx = to_double(start.x);
    const double sy = to_double(start.y);
    const double gx = to_double(goal.x);
    const double gy = to_double(goal.y);

    const double default_th = (gx != sx || gy != sy) ? std::atan2(gy - sy, gx - sx) : 0.0;
    const double resolved_s_th = opts.start_theta.has_value() ? *opts.start_theta : default_th;
    const bool free_goal_heading = !opts.goal_theta.has_value();
    const double resolved_g_th = free_goal_heading ? 0.0 : *opts.goal_theta;

    DiffDriveOptions resolved_opts = opts;
    resolved_opts.start_theta = resolved_s_th;

    return path_find_diff(
        carte,
        Pose2D{sx, sy, resolved_s_th},
        Pose2D{gx, gy, resolved_g_th},
        resolved_opts,
        free_goal_heading
    );
}

}  // namespace nantrobot
