#pragma once

#include "nantrobot_pathfinding/path_planner.hpp"

#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/srv/get_plan.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace nantrobot {

class PathPlannerNode : public rclcpp::Node {
public:
    explicit PathPlannerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    std::string resolve_resource_path(
        const std::string& param_value,
        const std::string& default_relative_path
    ) const;

    rcl_interfaces::msg::SetParametersResult handle_parameters_update(
        const std::vector<rclcpp::Parameter>& parameters
    );

    void handle_compute_path(
        const std::shared_ptr<nav_msgs::srv::GetPlan::Request> request,
        std::shared_ptr<nav_msgs::srv::GetPlan::Response> response
    );

    void publish_markers(const std::optional<std::vector<Vec3>>& path_opt);

    std::unique_ptr<PathPlanner> planner_;
    std::mutex planner_mutex_;

    PlannerMode planner_mode_{PlannerMode::GRAPH};
    bool use_start_orientation_{true};
    bool use_goal_orientation_{false};
    double sample_step_{0.05};

    std::string frame_id_;
    double marker_line_width_{0.05};
    double waypoint_marker_scale_{0.15};

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_cb_handle_;
    rclcpp::Service<nav_msgs::srv::GetPlan>::SharedPtr service_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr duration_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
};

}  // namespace nantrobot
