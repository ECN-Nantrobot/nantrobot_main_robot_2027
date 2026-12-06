#include "gripper_mux.hpp"

#include <algorithm>
#include <stdexcept>

namespace nantrobot_control {

GripperMux::GripperMux()
    : Node("gripper_mux",
           rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)) {
  const auto output = get_string("output", "/hardware/gripper");
  hardware_rotate = rclcpp_action::create_client<RotateGripper>(this, output + "/rotate");
  hardware_suction = create_client<SetSuction>(output + "/set_suction");
  for (const auto &name : group_names("locks"))
    add_lock(name);
  for (const auto &name : group_names("sources"))
    add_source(name);
  if (sources.empty())
    throw std::invalid_argument("gripper_mux needs at least one source");
  // Catches lock timeouts, which arrive as silence rather than as a message.
  lock_timer = create_wall_timer(std::chrono::milliseconds(20), [this] { check_locks(); });
}

void GripperMux::add_lock(const std::string &name) {
  const auto key = "locks." + name + ".";
  auto lock = std::make_unique<Lock>();
  lock->name = name;
  lock->priority = get_int(key + "priority");
  lock->timeout = std::chrono::duration<double>(get_double(key + "timeout", 0.0));
  lock->subscription = create_subscription<std_msgs::msg::Bool>(
      get_string(key + "topic"), 10,
      [this, raw = lock.get()](const std_msgs::msg::Bool &msg) { receive_lock(*raw, msg.data); });
  locks.push_back(std::move(lock));
}

void GripperMux::add_source(const std::string &name) {
  const auto key = "sources." + name + ".";
  auto source = std::make_unique<Source>();
  source->name = name;
  source->priority = get_int(key + "priority");
  const auto ns = get_string(key + "namespace");
  const Source *raw = source.get();
  source->rotate = rclcpp_action::create_server<RotateGripper>(
      this, ns + "/rotate",
      [this, raw](const rclcpp_action::GoalUUID &, std::shared_ptr<const RotateGripper::Goal>) {
        return accept_goal(*raw);
      },
      [this](const std::shared_ptr<ServerHandle> &upstream) { return cancel_goal(upstream); },
      [this, raw](const std::shared_ptr<ServerHandle> &upstream) { forward_goal(*raw, upstream); });
  source->suction = create_service<SetSuction>(
      ns + "/set_suction",
      [this, raw](std::shared_ptr<rmw_request_id_t> header,
                  std::shared_ptr<SetSuction::Request> request) {
        forward_suction(*raw, header, request);
      });
  sources.push_back(std::move(source));
}

// The names under a prefix, such as teleop and strategy for sources.teleop.priority and
// sources.strategy.namespace.
std::vector<std::string> GripperMux::group_names(const std::string &prefix) {
  std::vector<std::string> names;
  for (const auto &full : list_parameters({prefix}, 3).names) {
    const auto rest = full.substr(prefix.size() + 1);
    const auto name = rest.substr(0, rest.find('.'));
    if (std::find(names.begin(), names.end(), name) == names.end())
      names.push_back(name);
  }
  return names;
}

std::string GripperMux::get_string(const std::string &name, std::optional<std::string> fallback) {
  if (has_parameter(name))
    return get_parameter(name).as_string();
  if (fallback)
    return *fallback;
  throw std::invalid_argument("Missing parameter " + name);
}

int GripperMux::get_int(const std::string &name) {
  if (!has_parameter(name))
    throw std::invalid_argument("Missing parameter " + name);
  return static_cast<int>(get_parameter(name).as_int());
}

double GripperMux::get_double(const std::string &name, double fallback) {
  if (!has_parameter(name))
    return fallback;
  const auto parameter = get_parameter(name);
  return parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
             ? static_cast<double>(parameter.as_int())
             : parameter.as_double();
}

} // namespace nantrobot_control

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<nantrobot_control::GripperMux>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("gripper_mux"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
