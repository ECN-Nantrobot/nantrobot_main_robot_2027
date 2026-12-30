#include "nantrobot_pathfinding/path_planner_node.hpp"

#include "rclcpp/rclcpp.hpp"

#include <exception>
#include <memory>

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<nantrobot::PathPlannerNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(
            rclcpp::get_logger("path_planner_node"),
            "Arret fatal du noeud path_planner_node : %s",
            e.what()
        );
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
