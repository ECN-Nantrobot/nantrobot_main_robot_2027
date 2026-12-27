#include "nantrobot_pathfinding/path_planner_node.hpp"

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <stdexcept>

namespace nantrobot {

namespace {

visualization_msgs::msg::Marker make_polygon_marker(
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    const std::string& ns,
    int id,
    const Surface& surface,
    double line_width,
    float r,
    float g,
    float b,
    float a,
    double z_offset = 0.0
) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = stamp;
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = line_width;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = a;

    marker.points.reserve(surface.vertices.size() + 1);
    for (const auto& v : surface.vertices) {
        geometry_msgs::msg::Point pt;
        pt.x = to_double(v.x);
        pt.y = to_double(v.y);
        pt.z = to_double(v.z) + z_offset;
        marker.points.push_back(pt);
    }
    if (!surface.vertices.empty()) {
        geometry_msgs::msg::Point pt;
        pt.x = to_double(surface.vertices.front().x);
        pt.y = to_double(surface.vertices.front().y);
        pt.z = to_double(surface.vertices.front().z) + z_offset;
        marker.points.push_back(pt);
    }

    return marker;
}

}  // namespace

PathPlannerNode::PathPlannerNode(const rclcpp::NodeOptions& options)
    : Node("path_planner_node", options) {
    const std::string map_file_param = this->declare_parameter<std::string>("map_file", "");
    const std::string robot_file_param = this->declare_parameter<std::string>("robot_file", "");
    const double robot_size_param = this->declare_parameter<double>("robot_size", -1.0);
    const double robot_speed_param = this->declare_parameter<double>("robot_speed", -1.0);
    const double robot_accel_param = this->declare_parameter<double>("robot_acceleration", -1.0);
    const double robot_omega_param = this->declare_parameter<double>("robot_angular_speed", -1.0);
    const double robot_alpha_param =
        this->declare_parameter<double>("robot_angular_acceleration", -1.0);
    const double robot_wheelbase_param = this->declare_parameter<double>("robot_wheelbase", -1.0);
    const double robot_turning_radius_param =
        this->declare_parameter<double>("robot_turning_radius", -1.0);

    const std::string planner_mode_param =
        this->declare_parameter<std::string>("planner_mode", "graph");
    planner_mode_ = planner_mode_from_string(planner_mode_param);
    use_start_orientation_ = this->declare_parameter<bool>("use_start_orientation", true);
    use_goal_orientation_ = this->declare_parameter<bool>("use_goal_orientation", false);
    sample_step_ = this->declare_parameter<double>("sample_step", 0.05);
    if (!std::isfinite(sample_step_) || sample_step_ <= 0.0) {
        throw std::invalid_argument("sample_step doit etre fini et > 0.");
    }

    frame_id_ = this->declare_parameter<std::string>("frame_id", "map");
    const std::string service_name =
        this->declare_parameter<std::string>("compute_path_service", "compute_path");
    const std::string path_topic =
        this->declare_parameter<std::string>("path_topic", "planned_path");
    const std::string duration_topic =
        this->declare_parameter<std::string>("duration_topic", "path_duration");
    const std::string markers_topic =
        this->declare_parameter<std::string>("markers_topic", "map_markers");
    marker_line_width_ = this->declare_parameter<double>("marker_line_width", 0.05);
    waypoint_marker_scale_ = this->declare_parameter<double>("waypoint_marker_scale", 0.15);

    const std::string map_path = resolve_resource_path(map_file_param, "data/map_data.txt");

    const bool has_size_override = (robot_size_param >= 0.0);
    const bool has_speed_override = (robot_speed_param >= 0.0);
    const bool has_accel_override = (robot_accel_param >= 0.0);
    const bool has_omega_override = (robot_omega_param >= 0.0);
    const bool has_alpha_override = (robot_alpha_param >= 0.0);
    const bool has_wheelbase_override = (robot_wheelbase_param >= 0.0);
    const bool has_radius_override = (robot_turning_radius_param >= 0.0);

    std::map<std::string, Fraction> file_params;
    std::string robot_path;
    if (!(has_size_override && has_speed_override && has_accel_override)) {
        robot_path = resolve_resource_path(robot_file_param, "data/robot_data.txt");
        file_params = charger_parametres_robot(robot_path);
    } else if (!robot_file_param.empty() &&
               !(has_omega_override && has_alpha_override && has_wheelbase_override &&
                 has_radius_override)) {
        robot_path = resolve_resource_path(robot_file_param, "data/robot_data.txt");
        file_params = charger_parametres_robot(robot_path);
    }

    auto require_or_override = [&](const std::string& key, bool has_ov, double ov) -> Fraction {
        if (has_ov) {
            return PathPlanner::double_to_fraction_rounded(ov, 4);
        }
        const auto it = file_params.find(key);
        if (it == file_params.end()) {
            throw std::runtime_error(
                "Parametre manquant '" + key + "' dans : " + robot_path
            );
        }
        return it->second;
    };

    auto optional_or_override =
        [&](const std::string& key, bool has_ov, double ov, const Fraction& fallback) -> Fraction {
        if (has_ov) {
            return PathPlanner::double_to_fraction_rounded(ov, 4);
        }
        const auto it = file_params.find(key);
        return (it != file_params.end()) ? it->second : fallback;
    };

    const Fraction r_size = require_or_override("robot_size", has_size_override, robot_size_param);
    const Fraction r_speed = require_or_override("robot_speed", has_speed_override, robot_speed_param);
    const Fraction r_accel =
        require_or_override("robot_acceleration", has_accel_override, robot_accel_param);
    const Fraction default_r = (r_size > 0) ? (r_size * Fraction(2)) : Fraction(1, 5);
    const Fraction r_omega =
        optional_or_override("robot_angular_speed", has_omega_override, robot_omega_param, Fraction(3));
    const Fraction r_alpha = optional_or_override(
        "robot_angular_acceleration", has_alpha_override, robot_alpha_param, Fraction(2)
    );
    const Fraction r_wheelbase =
        optional_or_override("robot_wheelbase", has_wheelbase_override, robot_wheelbase_param, default_r);
    const Fraction r_turning_radius = optional_or_override(
        "robot_turning_radius", has_radius_override, robot_turning_radius_param, default_r
    );

    planner_ = std::make_unique<PathPlanner>(
        map_path,
        r_size,
        r_speed,
        r_accel,
        r_omega,
        r_alpha,
        r_wheelbase,
        r_turning_radius
    );

    params_cb_handle_ = this->add_on_set_parameters_callback(
        std::bind(&PathPlannerNode::handle_parameters_update, this, std::placeholders::_1)
    );

    rclcpp::QoS latched_qos(rclcpp::KeepLast(1));
    latched_qos.reliable();
    latched_qos.transient_local();

    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(path_topic, latched_qos);
    duration_pub_ = this->create_publisher<std_msgs::msg::Float64>(duration_topic, latched_qos);
    markers_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(markers_topic, latched_qos);

    service_ = this->create_service<nav_msgs::srv::GetPlan>(
        service_name,
        std::bind(
            &PathPlannerNode::handle_compute_path,
            this,
            std::placeholders::_1,
            std::placeholders::_2
        )
    );

    publish_markers(std::nullopt);

    RCLCPP_INFO(
        this->get_logger(),
        "PathPlannerNode initialise (carte: %s, mode=%s, robot_size=%.4f, speed=%.4f, accel=%.4f, "
        "omega=%.4f, alpha=%.4f, wheelbase=%.4f, R=%.4f, obstacles=%zu, service=%s)",
        map_path.c_str(),
        to_string(planner_mode_).c_str(),
        to_double(planner_->robot_size),
        to_double(planner_->robot_speed),
        to_double(planner_->robot_acceleration),
        to_double(planner_->robot_angular_speed),
        to_double(planner_->robot_angular_acceleration),
        to_double(planner_->robot_wheelbase),
        to_double(planner_->turning_radius),
        planner_->carte.obstacles.size(),
        service_name.c_str()
    );
}

rcl_interfaces::msg::SetParametersResult PathPlannerNode::handle_parameters_update(
    const std::vector<rclcpp::Parameter>& parameters
) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    auto extract_positive_double =
        [](const rclcpp::Parameter& param, double& out, std::string& err) -> bool {
        double val = 0.0;
        if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            val = param.as_double();
        } else if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
            val = static_cast<double>(param.as_int());
        } else {
            err = param.get_name() + " doit etre numerique et > 0.";
            return false;
        }
        if (!std::isfinite(val) || val <= 0.0) {
            err = param.get_name() + " doit etre fini et > 0.";
            return false;
        }
        out = val;
        return true;
    };

    std::lock_guard<std::mutex> lock(planner_mutex_);
    PlannerMode new_mode = planner_mode_;
    bool new_use_start = use_start_orientation_;
    bool new_use_goal = use_goal_orientation_;
    double new_sample_step = sample_step_;
    double new_marker_line_width = marker_line_width_;
    double new_waypoint_marker_scale = waypoint_marker_scale_;

    Fraction new_robot_speed = planner_->robot_speed;
    Fraction new_robot_acceleration = planner_->robot_acceleration;
    Fraction new_robot_angular_speed = planner_->robot_angular_speed;
    Fraction new_robot_angular_acceleration = planner_->robot_angular_acceleration;
    Fraction new_robot_wheelbase = planner_->robot_wheelbase;
    Fraction new_turning_radius = planner_->turning_radius;

    for (const auto& param : parameters) {
        const auto& name = param.get_name();
        if (name == "planner_mode") {
            if (param.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
                result.successful = false;
                result.reason = "planner_mode doit etre une chaine ('graph', 'dubins' ou 'diff').";
                return result;
            }
            try {
                new_mode = planner_mode_from_string(param.as_string());
            } catch (const std::exception& e) {
                result.successful = false;
                result.reason = e.what();
                return result;
            }
        } else if (name == "use_start_orientation") {
            if (param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
                result.successful = false;
                result.reason = "use_start_orientation doit etre un booleen.";
                return result;
            }
            new_use_start = param.as_bool();
        } else if (name == "use_goal_orientation") {
            if (param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
                result.successful = false;
                result.reason = "use_goal_orientation doit etre un booleen.";
                return result;
            }
            new_use_goal = param.as_bool();
        } else if (name == "sample_step" || name == "marker_line_width" ||
                   name == "waypoint_marker_scale" || name == "robot_speed" ||
                   name == "robot_acceleration" || name == "robot_angular_speed" ||
                   name == "robot_angular_acceleration" || name == "robot_wheelbase" ||
                   name == "robot_turning_radius") {
            double val = 0.0;
            std::string err;
            if (!extract_positive_double(param, val, err)) {
                result.successful = false;
                result.reason = err;
                return result;
            }
            if (name == "sample_step") {
                new_sample_step = val;
            } else if (name == "marker_line_width") {
                new_marker_line_width = val;
            } else if (name == "waypoint_marker_scale") {
                new_waypoint_marker_scale = val;
            } else if (name == "robot_speed") {
                new_robot_speed = PathPlanner::double_to_fraction_rounded(val, 4);
            } else if (name == "robot_acceleration") {
                new_robot_acceleration = PathPlanner::double_to_fraction_rounded(val, 4);
            } else if (name == "robot_angular_speed") {
                new_robot_angular_speed = PathPlanner::double_to_fraction_rounded(val, 4);
            } else if (name == "robot_angular_acceleration") {
                new_robot_angular_acceleration = PathPlanner::double_to_fraction_rounded(val, 4);
            } else if (name == "robot_wheelbase") {
                new_robot_wheelbase = PathPlanner::double_to_fraction_rounded(val, 4);
            } else if (name == "robot_turning_radius") {
                new_turning_radius = PathPlanner::double_to_fraction_rounded(val, 4);
            }
        } else if (name == "map_file" || name == "robot_file" || name == "robot_size" ||
                   name == "frame_id" || name == "compute_path_service" ||
                   name == "path_topic" || name == "duration_topic" || name == "markers_topic") {
            result.successful = false;
            result.reason =
                "Le parametre '" + name + "' ne peut pas etre modifie a chaud (redemarrer le noeud).";
            return result;
        }
    }

    planner_mode_ = new_mode;
    use_start_orientation_ = new_use_start;
    use_goal_orientation_ = new_use_goal;
    sample_step_ = new_sample_step;
    marker_line_width_ = new_marker_line_width;
    waypoint_marker_scale_ = new_waypoint_marker_scale;

    planner_->robot_speed = new_robot_speed;
    planner_->robot_acceleration = new_robot_acceleration;
    planner_->robot_angular_speed = new_robot_angular_speed;
    planner_->robot_angular_acceleration = new_robot_angular_acceleration;
    planner_->robot_wheelbase = new_robot_wheelbase;
    planner_->turning_radius = new_turning_radius;
    return result;
}

std::string PathPlannerNode::resolve_resource_path(
    const std::string& param_value,
    const std::string& default_relative_path
) const {
    const std::filesystem::path share_dir =
        ament_index_cpp::get_package_share_directory("nantrobot_pathfinding");

    if (param_value.empty()) {
        return (share_dir / default_relative_path).string();
    }

    std::filesystem::path p(param_value);
    if (p.is_absolute() || std::filesystem::exists(p)) {
        return p.string();
    }

    const std::filesystem::path in_share = share_dir / p;
    if (std::filesystem::exists(in_share)) {
        return in_share.string();
    }
    return p.string();
}

void PathPlannerNode::handle_compute_path(
    const std::shared_ptr<nav_msgs::srv::GetPlan::Request> request,
    std::shared_ptr<nav_msgs::srv::GetPlan::Response> response
) {
    const rclcpp::Time stamp = this->now();
    response->plan.header.frame_id = frame_id_;
    response->plan.header.stamp = stamp;

    const auto& s_pos = request->start.pose.position;
    const auto& g_pos = request->goal.pose.position;

    if (!std::isfinite(s_pos.x) || !std::isfinite(s_pos.y) || !std::isfinite(s_pos.z) ||
        !std::isfinite(g_pos.x) || !std::isfinite(g_pos.y) || !std::isfinite(g_pos.z)) {
        RCLCPP_WARN(
            this->get_logger(),
            "Requete ignoree : coordonnees start/goal non finies (NaN/Inf)."
        );
        return;
    }

    if (!request->start.header.frame_id.empty() && request->start.header.frame_id != frame_id_) {
        RCLCPP_WARN(
            this->get_logger(),
            "start.header.frame_id ('%s') differe de frame_id ('%s') : aucune transformation TF2 appliquee, coordonnees interpretees dans '%s'.",
            request->start.header.frame_id.c_str(),
            frame_id_.c_str(),
            frame_id_.c_str()
        );
    }
    if (!request->goal.header.frame_id.empty() && request->goal.header.frame_id != frame_id_) {
        RCLCPP_WARN(
            this->get_logger(),
            "goal.header.frame_id ('%s') differe de frame_id ('%s') : aucune transformation TF2 appliquee, coordonnees interpretees dans '%s'.",
            request->goal.header.frame_id.c_str(),
            frame_id_.c_str(),
            frame_id_.c_str()
        );
    }
    if (request->tolerance > 0.0f) {
        RCLCPP_WARN_ONCE(
            this->get_logger(),
            "Le champ request.tolerance (> 0) est ignore : planification exacte vers le but."
        );
    }

    std::optional<std::vector<Vec3>> result;
    double duration_s = 0.0;
    PlannerMode active_mode = PlannerMode::GRAPH;

    const auto t0 = std::chrono::steady_clock::now();
    try {
        std::lock_guard<std::mutex> lock(planner_mutex_);
        active_mode = planner_mode_;
        const std::optional<double> start_th =
            use_start_orientation_ ? PathPlanner::yaw_from_pose(request->start.pose) : std::nullopt;
        response->plan = planner_->path_msg(
            request->start,
            request->goal,
            active_mode,
            frame_id_,
            stamp,
            use_start_orientation_,
            use_goal_orientation_,
            sample_step_
        );
        result = planner_->current_path;
        duration_s = planner_->plan_duration(active_mode, start_th);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Erreur pendant le calcul du chemin : %s", e.what());
        return;
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double elapsed_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count();

    if (!result.has_value() || result->empty()) {
        RCLCPP_WARN(
            this->get_logger(),
            "[%s] Aucun chemin trouve de (%.3f, %.3f) vers (%.3f, %.3f) [%.2f ms].",
            to_string(active_mode).c_str(),
            s_pos.x, s_pos.y, g_pos.x, g_pos.y, elapsed_ms
        );
        std_msgs::msg::Float64 dur_msg;
        dur_msg.data = 0.0;
        duration_pub_->publish(dur_msg);
        path_pub_->publish(response->plan);
        publish_markers(std::nullopt);
        return;
    }

    std_msgs::msg::Float64 dur_msg;
    dur_msg.data = duration_s;

    path_pub_->publish(response->plan);
    duration_pub_->publish(dur_msg);
    publish_markers(result);

    RCLCPP_INFO(
        this->get_logger(),
        "[%s] Chemin trouve : %zu points, duree estimee=%.3f s, calcul=%.2f ms.",
        to_string(active_mode).c_str(),
        response->plan.poses.size(),
        duration_s,
        elapsed_ms
    );
}

void PathPlannerNode::publish_markers(const std::optional<std::vector<Vec3>>& path_opt) {
    const rclcpp::Time stamp = this->now();
    visualization_msgs::msg::MarkerArray array;

    // Nettoyage prealable des anciens marqueurs
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header.frame_id = frame_id_;
    clear_marker.header.stamp = stamp;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear_marker);

    std::lock_guard<std::mutex> lock(planner_mutex_);

    // Bordure brute de la carte (gris clair)
    array.markers.push_back(make_polygon_marker(
        frame_id_, stamp, "map_raw_boundary", 0,
        planner_->raw_carte.dimension, marker_line_width_,
        0.75f, 0.75f, 0.75f, 1.0f, 0.0
    ));

    // Bordure navigable apres reduction de robot_size (cyan)
    array.markers.push_back(make_polygon_marker(
        frame_id_, stamp, "map_navigable_boundary", 0,
        planner_->carte.dimension, marker_line_width_,
        0.0f, 0.9f, 1.0f, 1.0f, 0.01
    ));

    // Obstacles bruts (rouge fonce)
    for (std::size_t i = 0; i < planner_->raw_carte.obstacles.size(); ++i) {
        array.markers.push_back(make_polygon_marker(
            frame_id_, stamp, "raw_obstacles", static_cast<int>(i),
            planner_->raw_carte.obstacles[i], marker_line_width_,
            0.7f, 0.1f, 0.1f, 1.0f, 0.02
        ));
    }

    // Obstacles gonfles et fusionnes (orange)
    for (std::size_t i = 0; i < planner_->carte.obstacles.size(); ++i) {
        array.markers.push_back(make_polygon_marker(
            frame_id_, stamp, "inflated_obstacles", static_cast<int>(i),
            planner_->carte.obstacles[i], marker_line_width_,
            1.0f, 0.55f, 0.0f, 1.0f, 0.03
        ));
    }

    // Waypoints du chemin courant (spheres vertes)
    if (path_opt.has_value() && !path_opt->empty()) {
        visualization_msgs::msg::Marker pts_marker;
        pts_marker.header.frame_id = frame_id_;
        pts_marker.header.stamp = stamp;
        pts_marker.ns = "path_waypoints";
        pts_marker.id = 0;
        pts_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        pts_marker.action = visualization_msgs::msg::Marker::ADD;
        pts_marker.pose.orientation.w = 1.0;
        pts_marker.scale.x = waypoint_marker_scale_;
        pts_marker.scale.y = waypoint_marker_scale_;
        pts_marker.scale.z = waypoint_marker_scale_;
        pts_marker.color.r = 0.1f;
        pts_marker.color.g = 0.9f;
        pts_marker.color.b = 0.2f;
        pts_marker.color.a = 1.0f;

        pts_marker.points.reserve(path_opt->size());
        for (const auto& wp : *path_opt) {
            geometry_msgs::msg::Point pt;
            pt.x = to_double(wp.x);
            pt.y = to_double(wp.y);
            pt.z = to_double(wp.z) + 0.05;
            pts_marker.points.push_back(pt);
        }
        array.markers.push_back(std::move(pts_marker));
    }

    markers_pub_->publish(array);
}

}  // namespace nantrobot
