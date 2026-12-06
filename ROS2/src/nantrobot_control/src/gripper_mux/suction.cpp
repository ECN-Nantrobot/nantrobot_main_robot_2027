#include "gripper_mux.hpp"

namespace nantrobot_control {

// Answered later, once the bridge replies, so the executor is never blocked.
void GripperMux::forward_suction(const Source &source,
                                 const std::shared_ptr<rmw_request_id_t> &header,
                                 const std::shared_ptr<SetSuction::Request> &request) {
  const auto refuse = [&](const std::string &message) {
    SetSuction::Response response;
    response.success = false;
    response.message = message;
    source.suction->send_response(*header, response);
  };
  if (const auto *lock = blocking_lock(source))
    return refuse("Lock " + lock->name + " engaged");
  if (!hardware_suction->service_is_ready())
    return refuse("The bridge is not available");
  hardware_suction->async_send_request(
      request, [service = source.suction, header](rclcpp::Client<SetSuction>::SharedFuture reply) {
        service->send_response(*header, *reply.get());
      });
}

} // namespace nantrobot_control
