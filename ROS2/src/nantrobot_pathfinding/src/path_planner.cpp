#include "nantrobot_pathfinding/path_planner.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace nantrobot {

namespace {

std::string trim(const std::string& s) {
    const std::size_t debut = s.find_first_not_of(" \t\r\n");
    if (debut == std::string::npos) {
        return "";
    }
    const std::size_t fin = s.find_last_not_of(" \t\r\n");
    return s.substr(debut, fin - debut + 1);
}

std::string strip_comment(const std::string& line) {
    const std::size_t hash_pos = line.find('#');
    if (hash_pos != std::string::npos) {
        return trim(line.substr(0, hash_pos));
    }
    return trim(line);
}

std::vector<std::string> split(const std::string& s, char delim) {
    std::vector<std::string> parts;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, delim)) {
        parts.push_back(item);
    }
    return parts;
}

Vec3 parse_vec3(const std::string& token) {
    const auto coords = split(trim(token), ',');
    if (coords.size() != 2 && coords.size() != 3) {
        throw std::runtime_error("Coordonnees invalides dans map_data.txt : " + token);
    }
    const Fraction x = to_fraction(trim(coords[0]));
    const Fraction y = to_fraction(trim(coords[1]));
    const Fraction z = (coords.size() == 3) ? to_fraction(trim(coords[2])) : Fraction(0);
    return Vec3(x, y, z);
}

Fraction float_to_fraction(float v) {
    return PathPlanner::double_to_fraction_rounded(static_cast<double>(v), 4);
}

Vec3 vector_float_to_vec3(const std::vector<float>& pt) {
    if (pt.size() != 2 && pt.size() != 3) {
        throw std::invalid_argument("Un point float doit contenir 2 ou 3 coordonnees.");
    }
    const Fraction x = float_to_fraction(pt[0]);
    const Fraction y = float_to_fraction(pt[1]);
    const Fraction z = (pt.size() == 3) ? float_to_fraction(pt[2]) : Fraction(0);
    return Vec3(x, y, z);
}

std::vector<float> vec3_to_vector_float(const Vec3& pt) {
    return {
        pt.x.convert_to<float>(),
        pt.y.convert_to<float>(),
        pt.z.convert_to<float>()
    };
}

Fraction require_param(
    const std::map<std::string, Fraction>& params,
    const std::string& key,
    const std::filesystem::path& robot_file
) {
    const auto it = params.find(key);
    if (it == params.end()) {
        throw std::runtime_error(
            "Parametre manquant '" + key + "' dans : " + robot_file.string()
        );
    }
    return it->second;
}

Fraction optional_param(
    const std::map<std::string, Fraction>& params,
    const std::string& key,
    const Fraction& fallback
) {
    const auto it = params.find(key);
    return (it != params.end()) ? it->second : fallback;
}

std::vector<Vec3> simplify_collinear_waypoints(const std::vector<Vec3>& waypoints) {
    std::vector<Vec3> simplified;
    simplified.reserve(waypoints.size());
    for (const auto& pt : waypoints) {
        if (!simplified.empty() && pt == simplified.back()) {
            continue;
        }
        while (simplified.size() >= 2) {
            const Vec3 d1 = simplified.back() - simplified[simplified.size() - 2];
            const Vec3 d2 = pt - simplified.back();
            if (d1.cross(d2).is_zero() && d1.dot(d2) > 0) {
                simplified.pop_back();
            } else {
                break;
            }
        }
        simplified.push_back(pt);
    }
    return simplified;
}

}  // namespace

PlannerMode planner_mode_from_string(const std::string& mode) {
    std::string lower = trim(mode);
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    if (lower == "graph") {
        return PlannerMode::GRAPH;
    }
    if (lower == "dubins") {
        return PlannerMode::DUBINS;
    }
    if (lower == "diff") {
        return PlannerMode::DIFF;
    }
    throw std::invalid_argument(
        "Mode de planification invalide '" + mode + "' (attendu : 'graph', 'dubins' ou 'diff')."
    );
}

std::string to_string(PlannerMode mode) {
    switch (mode) {
        case PlannerMode::GRAPH:
            return "graph";
        case PlannerMode::DUBINS:
            return "dubins";
        case PlannerMode::DIFF:
            return "diff";
    }
    return "graph";
}

std::vector<Surface> charger_map_data(const std::filesystem::path& chemin_fichier) {
    std::ifstream ifs(chemin_fichier);
    if (!ifs.is_open()) {
        throw std::runtime_error("Impossible d'ouvrir : " + chemin_fichier.string());
    }

    std::vector<Surface> surfaces;
    std::string ligne;
    while (std::getline(ifs, ligne)) {
        const std::string cleaned = strip_comment(ligne);
        if (cleaned.empty()) {
            continue;
        }
        if (cleaned.find('|') != std::string::npos) {
            // Format C++ : polygones separes par ';', sommets separes par '|'
            for (const auto& bloc : split(cleaned, ';')) {
                const std::string bloc_clean = trim(bloc);
                if (bloc_clean.empty()) {
                    continue;
                }
                std::vector<Vec3> sommets;
                for (const auto& pt_str : split(bloc_clean, '|')) {
                    const std::string pt_clean = trim(pt_str);
                    if (!pt_clean.empty()) {
                        sommets.push_back(parse_vec3(pt_clean));
                    }
                }
                if (sommets.size() < 3) {
                    throw std::runtime_error("Un polygone doit contenir au moins 3 sommets.");
                }
                surfaces.emplace_back(sommets);
            }
        } else {
            // Format Python : un polygone par ligne, sommets separes par ';'
            std::vector<Vec3> sommets;
            for (const auto& pt_str : split(cleaned, ';')) {
                const std::string pt_clean = trim(pt_str);
                if (!pt_clean.empty()) {
                    sommets.push_back(parse_vec3(pt_clean));
                }
            }
            if (!sommets.empty()) {
                if (sommets.size() < 3) {
                    throw std::runtime_error("Un polygone doit contenir au moins 3 sommets.");
                }
                surfaces.emplace_back(sommets);
            }
        }
    }

    if (surfaces.empty()) {
        throw std::runtime_error("Aucune surface trouvee dans : " + chemin_fichier.string());
    }
    return surfaces;
}

std::map<std::string, Fraction> charger_parametres_robot(const std::filesystem::path& chemin_fichier) {
    std::ifstream ifs(chemin_fichier);
    if (!ifs.is_open()) {
        throw std::runtime_error("Impossible d'ouvrir : " + chemin_fichier.string());
    }

    std::map<std::string, Fraction> valeurs;
    std::string ligne;
    while (std::getline(ifs, ligne)) {
        const std::string cleaned = strip_comment(ligne);
        if (cleaned.empty()) {
            continue;
        }
        const std::size_t pos = cleaned.find('=');
        if (pos == std::string::npos) {
            continue;
        }
        const std::string cle = trim(cleaned.substr(0, pos));
        const std::string val = trim(cleaned.substr(pos + 1));
        if (!cle.empty() && !val.empty()) {
            valeurs[cle] = to_fraction(val);
        }
    }
    return valeurs;
}

Fraction PathPlanner::double_to_fraction_rounded(double value, int decimals) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument("Impossible de convertir NaN ou Inf en Fraction.");
    }
    if (decimals < 0 || decimals > 15) {
        throw std::invalid_argument("Nombre de decimales invalide (0..15).");
    }
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(decimals) << value;
    return to_fraction(oss.str());
}

Fraction PathPlanner::default_radius() const {
    return (robot_size > 0) ? (robot_size * Fraction(2)) : Fraction(1, 5);
}

void PathPlanner::init_maps(const std::vector<Surface>& surfaces) {
    if (robot_size < 0) {
        throw std::invalid_argument("robot_size doit etre >= 0.");
    }
    if (robot_speed <= 0) {
        throw std::invalid_argument("robot_speed doit etre > 0.");
    }
    if (robot_acceleration <= 0) {
        throw std::invalid_argument("robot_acceleration doit etre > 0.");
    }
    if (robot_angular_speed <= 0) {
        throw std::invalid_argument("robot_angular_speed doit etre > 0.");
    }
    if (robot_angular_acceleration <= 0) {
        throw std::invalid_argument("robot_angular_acceleration doit etre > 0.");
    }
    if (robot_wheelbase <= 0) {
        throw std::invalid_argument("robot_wheelbase doit etre > 0.");
    }
    if (turning_radius <= 0) {
        throw std::invalid_argument("turning_radius doit etre > 0.");
    }
    if (surfaces.empty()) {
        throw std::runtime_error("Aucune surface disponible pour initialiser la carte.");
    }

    raw_carte = Map2D(surfaces[0]);
    for (std::size_t i = 1; i < surfaces.size(); ++i) {
        raw_carte.add_obstacle(surfaces[i]);
    }

    carte = raw_carte;
    if (robot_size > 0) {
        carte.map_taille(robot_size);
        carte.objet_taille(robot_size);
    }
    carte.map_simplify(true);
}

PathPlanner::PathPlanner(
    const std::filesystem::path& map_file,
    const std::filesystem::path& robot_file
)
    : raw_carte(Surface({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)})),
      carte(Surface({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)})) {
    const auto surfaces = charger_map_data(map_file);
    const auto params = charger_parametres_robot(robot_file);

    robot_size = require_param(params, "robot_size", robot_file);
    robot_speed = require_param(params, "robot_speed", robot_file);
    robot_acceleration = require_param(params, "robot_acceleration", robot_file);
    robot_angular_speed = optional_param(params, "robot_angular_speed", Fraction(3));
    robot_angular_acceleration = optional_param(params, "robot_angular_acceleration", Fraction(2));
    const Fraction def_r = default_radius();
    robot_wheelbase = optional_param(params, "robot_wheelbase", def_r);
    turning_radius = optional_param(params, "robot_turning_radius", def_r);

    init_maps(surfaces);
}

PathPlanner::PathPlanner(
    const std::filesystem::path& map_file,
    const Fraction& robot_size_,
    const Fraction& robot_speed_,
    const Fraction& robot_acceleration_
)
    : robot_size(robot_size_),
      robot_speed(robot_speed_),
      robot_acceleration(robot_acceleration_),
      robot_angular_speed(3),
      robot_angular_acceleration(2),
      raw_carte(Surface({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)})),
      carte(Surface({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)})) {
    const Fraction def_r = default_radius();
    robot_wheelbase = def_r;
    turning_radius = def_r;
    const auto surfaces = charger_map_data(map_file);
    init_maps(surfaces);
}

PathPlanner::PathPlanner(
    const std::filesystem::path& map_file,
    const Fraction& robot_size_,
    const Fraction& robot_speed_,
    const Fraction& robot_acceleration_,
    const Fraction& robot_angular_speed_,
    const Fraction& robot_angular_acceleration_,
    const Fraction& robot_wheelbase_,
    const Fraction& turning_radius_
)
    : robot_size(robot_size_),
      robot_speed(robot_speed_),
      robot_acceleration(robot_acceleration_),
      robot_angular_speed(robot_angular_speed_),
      robot_angular_acceleration(robot_angular_acceleration_),
      robot_wheelbase(robot_wheelbase_),
      turning_radius(turning_radius_),
      raw_carte(Surface({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)})),
      carte(Surface({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)})) {
    const auto surfaces = charger_map_data(map_file);
    init_maps(surfaces);
}

Vec3 PathPlanner::project_to_map_plane(const Vec3& pt) const {
    const Surface& dim = carte.dimension;
    // Cas rapide standard : plan horizontal normal a Z (ex. carte 2D ROS 2)
    if (dim.normal.x == 0 && dim.normal.y == 0) {
        return Vec3(pt.x, pt.y, dim.origin.z);
    }

    const Fraction norm_sq = dim.normal.dot(dim.normal);
    const Fraction dist_num = (pt - dim.origin).dot(dim.normal);
    if (dist_num == 0) {
        return pt;
    }
    return pt - (dist_num / norm_sq) * dim.normal;
}

std::optional<std::vector<Vec3>> PathPlanner::path(const Vec3& a, const Vec3& b) {
    current_path = path_find(carte, project_to_map_plane(a), project_to_map_plane(b));
    return current_path;
}

std::vector<std::vector<float>> PathPlanner::path_float(
    const std::vector<float>& a,
    const std::vector<float>& b
) {
    const auto res = path(vector_float_to_vec3(a), vector_float_to_vec3(b));
    if (!res.has_value()) {
        return {};
    }

    std::vector<std::vector<float>> sortie;
    sortie.reserve(res->size());
    for (const Vec3& pt : *res) {
        sortie.push_back(vec3_to_vector_float(pt));
    }
    return sortie;
}

std::optional<DubinsPath> PathPlanner::path_dubins(
    const Pose2D& a,
    const Pose2D& b,
    bool free_goal_heading,
    std::optional<double> turning_radius_override,
    double sample_step
) {
    DubinsOptions opts;
    opts.turning_radius = turning_radius_override.has_value()
                              ? *turning_radius_override
                              : to_double(turning_radius);
    opts.start_theta = a.theta;
    if (!free_goal_heading) {
        opts.goal_theta = b.theta;
    }

    current_dubins_path = path_find_dubins(carte, a, b, opts, free_goal_heading);
    if (!current_dubins_path.has_value()) {
        current_path = std::nullopt;
    } else {
        current_path = current_dubins_path->to_vec3_list(sample_step, carte.dimension.origin.z);
    }
    return current_dubins_path;
}

std::optional<DubinsPath> PathPlanner::path_dubins(
    const Vec3& a,
    const Vec3& b,
    std::optional<double> start_theta,
    std::optional<double> goal_theta,
    std::optional<double> turning_radius_override,
    double sample_step
) {
    const Vec3 pa = project_to_map_plane(a);
    const Vec3 pb = project_to_map_plane(b);
    DubinsOptions opts;
    opts.turning_radius = turning_radius_override.has_value()
                              ? *turning_radius_override
                              : to_double(turning_radius);
    opts.start_theta = start_theta;
    opts.goal_theta = goal_theta;

    current_dubins_path = path_find_dubins(carte, pa, pb, opts);
    if (!current_dubins_path.has_value()) {
        current_path = std::nullopt;
    } else {
        current_path = current_dubins_path->to_vec3_list(sample_step, carte.dimension.origin.z);
    }
    return current_dubins_path;
}

std::optional<DiffDrivePath> PathPlanner::path_diff(
    const Pose2D& a,
    const Pose2D& b,
    bool free_goal_heading,
    double sample_step
) {
    DiffDriveOptions opts;
    opts.wheelbase = to_double(robot_wheelbase);
    opts.preferred_radius = to_double(turning_radius);
    opts.start_theta = a.theta;
    if (!free_goal_heading) {
        opts.goal_theta = b.theta;
    }
    opts.v_max = to_double(robot_speed);
    opts.a_max = to_double(robot_acceleration);
    opts.omega_max = to_double(robot_angular_speed);
    opts.alpha_max = to_double(robot_angular_acceleration);

    current_diff_path = path_find_diff(carte, a, b, opts, free_goal_heading);
    if (!current_diff_path.has_value()) {
        current_path = std::nullopt;
    } else {
        current_path = current_diff_path->to_vec3_list(sample_step, carte.dimension.origin.z);
    }
    return current_diff_path;
}

std::optional<DiffDrivePath> PathPlanner::path_diff(
    const Vec3& a,
    const Vec3& b,
    std::optional<double> start_theta,
    std::optional<double> goal_theta,
    double sample_step
) {
    const Vec3 pa = project_to_map_plane(a);
    const Vec3 pb = project_to_map_plane(b);
    DiffDriveOptions opts;
    opts.wheelbase = to_double(robot_wheelbase);
    opts.preferred_radius = to_double(turning_radius);
    opts.start_theta = start_theta;
    opts.goal_theta = goal_theta;
    opts.v_max = to_double(robot_speed);
    opts.a_max = to_double(robot_acceleration);
    opts.omega_max = to_double(robot_angular_speed);
    opts.alpha_max = to_double(robot_angular_acceleration);

    current_diff_path = path_find_diff(carte, pa, pb, opts);
    if (!current_diff_path.has_value()) {
        current_path = std::nullopt;
    } else {
        current_path = current_diff_path->to_vec3_list(sample_step, carte.dimension.origin.z);
    }
    return current_diff_path;
}

std::optional<std::vector<Vec3>> PathPlanner::plan(
    const Vec3& a,
    const Vec3& b,
    PlannerMode mode,
    std::optional<double> start_theta,
    std::optional<double> goal_theta,
    double sample_step
) {
    switch (mode) {
        case PlannerMode::GRAPH:
            return path(a, b);
        case PlannerMode::DUBINS:
            (void)path_dubins(a, b, start_theta, goal_theta, std::nullopt, sample_step);
            return current_path;
        case PlannerMode::DIFF:
            (void)path_diff(a, b, start_theta, goal_theta, sample_step);
            return current_path;
    }
    return std::nullopt;
}

#ifdef NANTROBOT_ENABLE_ROS2
std::optional<double> PathPlanner::yaw_from_pose(const geometry_msgs::msg::Pose& pose) {
    const auto& q = pose.orientation;
    const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!std::isfinite(norm_sq) || norm_sq < 1e-12) {
        return std::nullopt;
    }
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z;
    return std::atan2(siny_cosp, cosy_cosp);
}

nav_msgs::msg::Path PathPlanner::to_nav_msgs_path(
    const std::vector<Vec3>& waypoints,
    const std::string& frame_id,
    const builtin_interfaces::msg::Time& stamp
) {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = frame_id;
    msg.header.stamp = stamp;
    msg.poses.reserve(waypoints.size());

    double last_yaw = 0.0;
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = frame_id;
        pose.header.stamp = stamp;
        pose.pose.position.x = to_double(waypoints[i].x);
        pose.pose.position.y = to_double(waypoints[i].y);
        pose.pose.position.z = to_double(waypoints[i].z);

        if (i + 1 < waypoints.size()) {
            const double dx = to_double(waypoints[i + 1].x - waypoints[i].x);
            const double dy = to_double(waypoints[i + 1].y - waypoints[i].y);
            last_yaw = std::atan2(dy, dx);
        }
        pose.pose.orientation.x = 0.0;
        pose.pose.orientation.y = 0.0;
        pose.pose.orientation.z = std::sin(last_yaw * 0.5);
        pose.pose.orientation.w = std::cos(last_yaw * 0.5);

        msg.poses.push_back(std::move(pose));
    }

    return msg;
}

nav_msgs::msg::Path PathPlanner::to_nav_msgs_path(
    const std::vector<Pose2D>& poses,
    const std::string& frame_id,
    const builtin_interfaces::msg::Time& stamp,
    double z
) {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = frame_id;
    msg.header.stamp = stamp;
    msg.poses.reserve(poses.size());

    for (const auto& p : poses) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = frame_id;
        pose.header.stamp = stamp;
        pose.pose.position.x = p.x;
        pose.pose.position.y = p.y;
        pose.pose.position.z = z;
        pose.pose.orientation.x = 0.0;
        pose.pose.orientation.y = 0.0;
        pose.pose.orientation.z = std::sin(p.theta * 0.5);
        pose.pose.orientation.w = std::cos(p.theta * 0.5);
        msg.poses.push_back(std::move(pose));
    }

    return msg;
}

nav_msgs::msg::Path PathPlanner::path_msg(
    const Vec3& a,
    const Vec3& b,
    const std::string& frame_id,
    const builtin_interfaces::msg::Time& stamp
) {
    const auto res = path(a, b);
    if (!res.has_value() || res->empty()) {
        nav_msgs::msg::Path empty_msg;
        empty_msg.header.frame_id = frame_id;
        empty_msg.header.stamp = stamp;
        return empty_msg;
    }
    return to_nav_msgs_path(*res, frame_id, stamp);
}

nav_msgs::msg::Path PathPlanner::path_msg(
    const geometry_msgs::msg::PoseStamped& start,
    const geometry_msgs::msg::PoseStamped& goal,
    const std::string& frame_id,
    const builtin_interfaces::msg::Time& stamp
) {
    return path_msg(start, goal, PlannerMode::GRAPH, frame_id, stamp, false, false, 0.05);
}

nav_msgs::msg::Path PathPlanner::path_msg(
    const geometry_msgs::msg::PoseStamped& start,
    const geometry_msgs::msg::PoseStamped& goal,
    PlannerMode mode,
    const std::string& frame_id,
    const builtin_interfaces::msg::Time& stamp,
    bool use_start_orientation,
    bool use_goal_orientation,
    double sample_step
) {
    const auto& s = start.pose.position;
    const auto& g = goal.pose.position;
    if (!std::isfinite(s.x) || !std::isfinite(s.y) || !std::isfinite(s.z) ||
        !std::isfinite(g.x) || !std::isfinite(g.y) || !std::isfinite(g.z)) {
        throw std::invalid_argument("Les coordonnees start/goal doivent etre finies.");
    }

    std::string resolved_frame = frame_id;
    if (resolved_frame.empty()) {
        if (!start.header.frame_id.empty()) {
            resolved_frame = start.header.frame_id;
        } else if (!goal.header.frame_id.empty()) {
            resolved_frame = goal.header.frame_id;
        } else {
            resolved_frame = "map";
        }
    }

    const Vec3 start_vec(
        double_to_fraction_rounded(s.x, 4),
        double_to_fraction_rounded(s.y, 4),
        double_to_fraction_rounded(s.z, 4)
    );
    const Vec3 goal_vec(
        double_to_fraction_rounded(g.x, 4),
        double_to_fraction_rounded(g.y, 4),
        double_to_fraction_rounded(g.z, 4)
    );

    const std::optional<double> start_th =
        use_start_orientation ? yaw_from_pose(start.pose) : std::nullopt;
    const std::optional<double> goal_th =
        use_goal_orientation ? yaw_from_pose(goal.pose) : std::nullopt;

    const double z_plane = to_double(carte.dimension.origin.z);
    if (mode == PlannerMode::DUBINS) {
        const auto dp = path_dubins(start_vec, goal_vec, start_th, goal_th, std::nullopt, sample_step);
        if (!dp.has_value()) {
            nav_msgs::msg::Path empty_msg;
            empty_msg.header.frame_id = resolved_frame;
            empty_msg.header.stamp = stamp;
            return empty_msg;
        }
        return to_nav_msgs_path(dp->sample(sample_step), resolved_frame, stamp, z_plane);
    }
    if (mode == PlannerMode::DIFF) {
        const auto dp = path_diff(start_vec, goal_vec, start_th, goal_th, sample_step);
        if (!dp.has_value()) {
            nav_msgs::msg::Path empty_msg;
            empty_msg.header.frame_id = resolved_frame;
            empty_msg.header.stamp = stamp;
            return empty_msg;
        }
        return to_nav_msgs_path(dp->sample(sample_step), resolved_frame, stamp, z_plane);
    }

    return path_msg(start_vec, goal_vec, resolved_frame, stamp);
}
#endif

double PathPlanner::compute_duration(
    const std::vector<Vec3>& waypoints,
    double max_speed,
    double max_acceleration
) {
    if (!std::isfinite(max_speed) || max_speed <= 0.0) {
        throw std::invalid_argument("max_speed doit etre fini et > 0.");
    }
    if (!std::isfinite(max_acceleration) || max_acceleration <= 0.0) {
        throw std::invalid_argument("max_acceleration doit etre fini et > 0.");
    }
    if (waypoints.size() < 2) {
        return 0.0;
    }

    const auto simplified = simplify_collinear_waypoints(waypoints);
    if (simplified.size() < 2) {
        return 0.0;
    }

    double total_time = 0.0;
    for (std::size_t i = 0; i + 1 < simplified.size(); ++i) {
        const double dx = to_double(simplified[i + 1].x - simplified[i].x);
        const double dy = to_double(simplified[i + 1].y - simplified[i].y);
        const double dz = to_double(simplified[i + 1].z - simplified[i].z);
        const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (len <= 1e-12) {
            continue;
        }
        total_time += trapezoid_profile(len, 0.0, 0.0, 0.0, max_speed, max_acceleration).total_duration;
    }

    return total_time;
}

double PathPlanner::compute_duration(
    const std::vector<Vec3>& waypoints,
    double max_speed,
    double max_acceleration,
    double max_angular_speed,
    double max_angular_acceleration,
    std::optional<double> start_theta
) {
    if (!std::isfinite(max_speed) || max_speed <= 0.0) {
        throw std::invalid_argument("max_speed doit etre fini et > 0.");
    }
    if (!std::isfinite(max_acceleration) || max_acceleration <= 0.0) {
        throw std::invalid_argument("max_acceleration doit etre fini et > 0.");
    }
    if (!std::isfinite(max_angular_speed) || max_angular_speed <= 0.0) {
        throw std::invalid_argument("max_angular_speed doit etre fini et > 0.");
    }
    if (!std::isfinite(max_angular_acceleration) || max_angular_acceleration <= 0.0) {
        throw std::invalid_argument("max_angular_acceleration doit etre fini et > 0.");
    }
    if (waypoints.size() < 2) {
        return 0.0;
    }

    const auto simplified = simplify_collinear_waypoints(waypoints);
    if (simplified.size() < 2) {
        return 0.0;
    }

    double total_time = 0.0;
    std::optional<double> prev_heading = start_theta;

    for (std::size_t i = 0; i + 1 < simplified.size(); ++i) {
        const double dx = to_double(simplified[i + 1].x - simplified[i].x);
        const double dy = to_double(simplified[i + 1].y - simplified[i].y);
        const double dz = to_double(simplified[i + 1].z - simplified[i].z);
        const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (len <= 1e-12) {
            continue;
        }
        const double heading = std::atan2(dy, dx);
        if (prev_heading.has_value()) {
            const double dtheta = std::abs(angle_diff(heading, *prev_heading));
            if (dtheta > 1e-9) {
                total_time += trapezoid_profile(
                    dtheta, 0.0, 0.0, 0.0, max_angular_speed, max_angular_acceleration
                ).total_duration;
            }
        }
        total_time += trapezoid_profile(len, 0.0, 0.0, 0.0, max_speed, max_acceleration).total_duration;
        prev_heading = heading;
    }

    return total_time;
}

double PathPlanner::path_duration(std::optional<double> start_theta) const {
    if (!current_path.has_value() || current_path->size() < 2) {
        return 0.0;
    }
    return compute_duration(
        *current_path,
        to_double(robot_speed),
        to_double(robot_acceleration),
        to_double(robot_angular_speed),
        to_double(robot_angular_acceleration),
        start_theta
    );
}

double PathPlanner::path_dubins_duration() const {
    if (!current_dubins_path.has_value()) {
        return 0.0;
    }
    return DubinsTimeProfile(
        *current_dubins_path,
        to_double(robot_speed),
        to_double(robot_acceleration),
        to_double(robot_angular_speed),
        to_double(robot_angular_acceleration)
    ).total_duration();
}

double PathPlanner::path_diff_duration() const {
    if (!current_diff_path.has_value()) {
        return 0.0;
    }
    return DiffDriveTimeProfile(
        *current_diff_path,
        to_double(robot_speed),
        to_double(robot_acceleration),
        to_double(robot_angular_speed),
        to_double(robot_angular_acceleration)
    ).total_duration();
}

double PathPlanner::plan_duration(
    PlannerMode mode,
    std::optional<double> start_theta
) const {
    switch (mode) {
        case PlannerMode::GRAPH:
            return path_duration(start_theta);
        case PlannerMode::DUBINS:
            return path_dubins_duration();
        case PlannerMode::DIFF:
            return path_diff_duration();
    }
    return 0.0;
}

}  // namespace nantrobot
