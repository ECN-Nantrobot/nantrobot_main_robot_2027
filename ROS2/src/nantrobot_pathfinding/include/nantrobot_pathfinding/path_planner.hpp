#pragma once

#include "nantrobot_pathfinding/fraction.hpp"
#include "nantrobot_pathfinding/geometry3d.hpp"
#include "nantrobot_pathfinding/map.hpp"
#include "nantrobot_pathfinding/path_finding.hpp"
#include "nantrobot_pathfinding/path_finding_diff.hpp"
#include "nantrobot_pathfinding/path_finding_dubins.hpp"

#ifdef NANTROBOT_ENABLE_ROS2
#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#endif

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace nantrobot {

enum class PlannerMode {
    GRAPH,
    DUBINS,
    DIFF,
};

PlannerMode planner_mode_from_string(const std::string& mode);
std::string to_string(PlannerMode mode);

std::vector<Surface> charger_map_data(const std::filesystem::path& chemin_fichier);
std::map<std::string, Fraction> charger_parametres_robot(const std::filesystem::path& chemin_fichier);

class PathPlanner {
public:
    Fraction robot_size{0};
    Fraction robot_speed{0};
    Fraction robot_acceleration{0};
    Fraction robot_angular_speed{3};
    Fraction robot_angular_acceleration{2};
    Fraction robot_wheelbase{0};
    Fraction turning_radius{0};

    Map2D raw_carte;
    Map2D carte;

    std::optional<std::vector<Vec3>> current_path;
    std::optional<DubinsPath> current_dubins_path;
    std::optional<DiffDrivePath> current_diff_path;

    PathPlanner(
        const std::filesystem::path& map_file = "data/map_data.txt",
        const std::filesystem::path& robot_file = "data/robot_data.txt"
    );

    PathPlanner(
        const std::filesystem::path& map_file,
        const Fraction& robot_size_,
        const Fraction& robot_speed_,
        const Fraction& robot_acceleration_
    );

    PathPlanner(
        const std::filesystem::path& map_file,
        const Fraction& robot_size_,
        const Fraction& robot_speed_,
        const Fraction& robot_acceleration_,
        const Fraction& robot_angular_speed_,
        const Fraction& robot_angular_acceleration_,
        const Fraction& robot_wheelbase_,
        const Fraction& turning_radius_
    );

    Vec3 project_to_map_plane(const Vec3& pt) const;

    std::optional<std::vector<Vec3>> path(const Vec3& a, const Vec3& b);
    std::vector<std::vector<float>> path_float(
        const std::vector<float>& a,
        const std::vector<float>& b
    );

    std::optional<DubinsPath> path_dubins(
        const Pose2D& a,
        const Pose2D& b,
        bool free_goal_heading = false,
        std::optional<double> turning_radius_override = std::nullopt,
        double sample_step = 0.05
    );

    std::optional<DubinsPath> path_dubins(
        const Vec3& a,
        const Vec3& b,
        std::optional<double> start_theta = std::nullopt,
        std::optional<double> goal_theta = std::nullopt,
        std::optional<double> turning_radius_override = std::nullopt,
        double sample_step = 0.05
    );

    std::optional<DiffDrivePath> path_diff(
        const Pose2D& a,
        const Pose2D& b,
        bool free_goal_heading = false,
        double sample_step = 0.05
    );

    std::optional<DiffDrivePath> path_diff(
        const Vec3& a,
        const Vec3& b,
        std::optional<double> start_theta = std::nullopt,
        std::optional<double> goal_theta = std::nullopt,
        double sample_step = 0.05
    );

    std::optional<std::vector<Vec3>> plan(
        const Vec3& a,
        const Vec3& b,
        PlannerMode mode = PlannerMode::GRAPH,
        std::optional<double> start_theta = std::nullopt,
        std::optional<double> goal_theta = std::nullopt,
        double sample_step = 0.05
    );

#ifdef NANTROBOT_ENABLE_ROS2
    static std::optional<double> yaw_from_pose(const geometry_msgs::msg::Pose& pose);

    static nav_msgs::msg::Path to_nav_msgs_path(
        const std::vector<Vec3>& waypoints,
        const std::string& frame_id = "map",
        const builtin_interfaces::msg::Time& stamp = builtin_interfaces::msg::Time{}
    );

    static nav_msgs::msg::Path to_nav_msgs_path(
        const std::vector<Pose2D>& poses,
        const std::string& frame_id = "map",
        const builtin_interfaces::msg::Time& stamp = builtin_interfaces::msg::Time{},
        double z = 0.0
    );

    nav_msgs::msg::Path path_msg(
        const Vec3& a,
        const Vec3& b,
        const std::string& frame_id = "map",
        const builtin_interfaces::msg::Time& stamp = builtin_interfaces::msg::Time{}
    );

    nav_msgs::msg::Path path_msg(
        const geometry_msgs::msg::PoseStamped& start,
        const geometry_msgs::msg::PoseStamped& goal,
        const std::string& frame_id = "",
        const builtin_interfaces::msg::Time& stamp = builtin_interfaces::msg::Time{}
    );

    nav_msgs::msg::Path path_msg(
        const geometry_msgs::msg::PoseStamped& start,
        const geometry_msgs::msg::PoseStamped& goal,
        PlannerMode mode,
        const std::string& frame_id = "",
        const builtin_interfaces::msg::Time& stamp = builtin_interfaces::msg::Time{},
        bool use_start_orientation = true,
        bool use_goal_orientation = false,
        double sample_step = 0.05
    );
#endif

    double path_duration(std::optional<double> start_theta = std::nullopt) const;
    double path_dubins_duration() const;
    double path_diff_duration() const;
    double plan_duration(
        PlannerMode mode,
        std::optional<double> start_theta = std::nullopt
    ) const;

    static Fraction double_to_fraction_rounded(double value, int decimals = 4);

    static double compute_duration(
        const std::vector<Vec3>& waypoints,
        double max_speed,
        double max_acceleration
    );

    static double compute_duration(
        const std::vector<Vec3>& waypoints,
        double max_speed,
        double max_acceleration,
        double max_angular_speed,
        double max_angular_acceleration,
        std::optional<double> start_theta = std::nullopt
    );

private:
    void init_maps(const std::vector<Surface>& surfaces);
    Fraction default_radius() const;
};

}  // namespace nantrobot
