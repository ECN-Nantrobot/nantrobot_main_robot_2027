#pragma once

#include "nantrobot_pathfinding/map.hpp"

#include <optional>
#include <utility>
#include <vector>

namespace nantrobot {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

double mod2pi(double angle);
double angle_diff(double a, double b);

struct Pose2D {
    double x{0.0};
    double y{0.0};
    double theta{0.0};

    Vec3 to_vec3(const Fraction& z = Fraction(0)) const;
};

struct DubinsSegment {
    char kind{'S'};  // 'L', 'S', 'R'
    double length{0.0};
    std::optional<double> radius;

    DubinsSegment(
        char kind_ = 'S',
        double length_ = 0.0,
        std::optional<double> radius_ = std::nullopt
    );
};

Pose2D advance_dubins_pose(
    const Pose2D& pose,
    char kind,
    double dist,
    double turning_radius
);

struct DubinsPath {
    Pose2D start;
    Pose2D goal;
    double turning_radius{0.2};
    std::vector<DubinsSegment> segments;

    double length() const;
    Pose2D pose_at_distance(double s) const;
    std::vector<Pose2D> sample(double step = 0.05) const;
    std::vector<Vec3> to_vec3_list(double step = 0.05, const Fraction& z = Fraction(0)) const;
};

struct TrapezoidResult {
    double position{0.0};
    double velocity{0.0};
    double total_duration{0.0};
};

TrapezoidResult trapezoid_profile(
    double d,
    double t,
    double v0,
    double v1,
    double v_max,
    double a_max
);

class DubinsTimeProfile {
public:
    struct Sample {
        Pose2D pose;
        double v{0.0};
        double omega{0.0};
    };

    DubinsTimeProfile(
        const DubinsPath& path,
        double v_max,
        double a_max,
        double omega_max,
        double alpha_max
    );

    double total_duration() const { return total_duration_; }
    Sample evaluate(double t) const;

private:
    DubinsPath path_;
    std::vector<DubinsSegment> segs_;
    std::vector<double> radii_;
    std::vector<double> kappas_;
    std::vector<double> v_lim_;
    std::vector<double> a_lim_;
    std::vector<double> v_j_;
    std::vector<double> seg_durs_;
    std::vector<Pose2D> seg_starts_;
    double total_duration_{0.0};
};

DubinsPath dubins_shortest_path(
    const Pose2D& start,
    const Pose2D& goal,
    double turning_radius
);

class CollisionChecker2D {
public:
    explicit CollisionChecker2D(const Map2D& carte);

    const Fraction& z0() const { return z0_; }
    double min_x() const { return dim_.min_x; }
    double max_x() const { return dim_.max_x; }
    double min_y() const { return dim_.min_y; }
    double max_y() const { return dim_.max_y; }

    bool point_valid(double x, double y) const;
    bool segment_valid(double x0, double y0, double x1, double y1) const;
    bool curve_valid(
        const Pose2D& start,
        const std::vector<DubinsSegment>& segments,
        double turning_radius,
        double sample_step
    ) const;

private:
    struct Polygon2D {
        struct Edge {
            double ax{0.0};
            double ay{0.0};
            double bx{0.0};
            double by{0.0};
        };

        std::vector<std::pair<double, double>> pts;
        std::vector<Edge> edges;
        double min_x{0.0};
        double max_x{0.0};
        double min_y{0.0};
        double max_y{0.0};

        explicit Polygon2D(const Surface& surf);
    };

    static bool point_on_segment(
        double px,
        double py,
        double ax,
        double ay,
        double bx,
        double by
    );
    static Location locate(double px, double py, const Polygon2D& poly);

    Fraction z0_{0};
    Polygon2D dim_;
    std::vector<Polygon2D> obstacles_;
};

struct DubinsOptions {
    double turning_radius{0.2};
    std::optional<double> start_theta;
    std::optional<double> goal_theta;
    std::optional<double> xy_resolution;
    int n_headings{16};
    std::optional<double> step_length;
    std::optional<double> collision_step;
    int max_iterations{15000};
};

std::optional<DubinsPath> path_find_dubins(
    const Map2D& carte,
    const Pose2D& start,
    const Pose2D& goal,
    const DubinsOptions& opts = {},
    bool free_goal_heading = false
);

std::optional<DubinsPath> path_find_dubins(
    const Map2D& carte,
    const Vec3& start,
    const Vec3& goal,
    const DubinsOptions& opts = {}
);

}  // namespace nantrobot
