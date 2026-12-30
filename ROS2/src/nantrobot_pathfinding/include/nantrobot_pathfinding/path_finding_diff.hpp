#pragma once

#include "nantrobot_pathfinding/map.hpp"
#include "nantrobot_pathfinding/path_finding_dubins.hpp"

#include <optional>
#include <utility>
#include <vector>

namespace nantrobot {

struct DiffSegment {
    char kind{'S'};  // 'S', 'L', 'R', 'P'
    double length{0.0};
    std::optional<double> radius;
    int direction{1};  // +1 avant, -1 arriere
    double angle{0.0};  // angle signe (rad) pour 'P'

    DiffSegment(
        char kind_ = 'S',
        double length_ = 0.0,
        std::optional<double> radius_ = std::nullopt,
        int direction_ = 1,
        double angle_ = 0.0
    );
};

Pose2D advance_diff_pose(
    const Pose2D& pose,
    char kind,
    double amount,
    std::optional<double> radius = std::nullopt,
    int direction = 1
);

struct DiffDrivePath {
    Pose2D start;
    Pose2D goal;
    double wheelbase{0.2};
    std::vector<DiffSegment> segments;

    double length() const;
    std::vector<Pose2D> sample(double step = 0.05) const;
    std::vector<Vec3> to_vec3_list(double step = 0.05, const Fraction& z = Fraction(0)) const;
    std::vector<std::pair<int, std::vector<Pose2D>>> polylines_by_direction(double step = 0.04) const;
};

class DiffDriveTimeProfile {
public:
    struct Sample {
        Pose2D pose;
        double v_signed{0.0};
        double omega{0.0};
        double v_left{0.0};
        double v_right{0.0};
    };

    DiffDriveTimeProfile(
        const DiffDrivePath& path,
        double v_max,
        double a_max,
        double omega_max,
        double alpha_max
    );

    double total_duration() const { return total_duration_; }
    Sample evaluate(double t) const;

private:
    DiffDrivePath path_;
    double wheelbase_{0.2};
    std::vector<DiffSegment> segs_;
    std::vector<double> v_lim_;
    std::vector<double> a_lim_;
    std::vector<double> kappas_;
    std::vector<double> v_j_;
    std::vector<double> seg_durs_;
    std::vector<Pose2D> seg_starts_;
    double total_duration_{0.0};
};

struct DiffDriveOptions {
    double wheelbase{0.2};
    double preferred_radius{0.25};
    std::optional<double> start_theta;
    std::optional<double> goal_theta;
    double v_max{0.3};
    double a_max{0.5};
    double omega_max{3.0};
    double alpha_max{2.0};
};

std::optional<DiffDrivePath> path_find_diff(
    const Map2D& carte,
    const Pose2D& start,
    const Pose2D& goal,
    const DiffDriveOptions& opts = {},
    bool free_goal_heading = false
);

std::optional<DiffDrivePath> path_find_diff(
    const Map2D& carte,
    const Vec3& start,
    const Vec3& goal,
    const DiffDriveOptions& opts = {}
);

}  // namespace nantrobot
