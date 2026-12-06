// Test-only adapters for the production codec and clock. Times at this boundary are ns.
#include "clock_sync.hpp"
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace nantrobot_hardware::mcu;

PYBIND11_MODULE(_mcu, module) {
  py::class_<FrameEncoder>(module, "Encoder")
    .def(py::init<std::uint8_t>())
    .def("drive", [](FrameEncoder &encoder, uint32_t seq, float speed, float yaw, uint8_t flags) {
      return encoder.encode(DriveCommand{seq, speed, yaw, flags});
    })
    .def("gripper", [](FrameEncoder &encoder, uint32_t seq, float rotation, uint8_t suction,
                       uint8_t flags) {
      return encoder.encode(GripperCommand{seq, rotation, suction, flags});
    })
    .def("sync", [](FrameEncoder &encoder, uint32_t id) {
      return encoder.encode(TimeSyncRequest{id});
    });

  py::class_<FrameDecoder>(module, "Decoder")
    .def(py::init<std::uint8_t>())
    .def("consume_gripper", [](FrameDecoder &decoder, const std::string &bytes) {
      py::list result;
      for (const auto &message : decoder.consume(
             reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size())) {
        if (const auto *feedback = std::get_if<GripperFeedback>(&message))
          result.append(py::make_tuple(feedback->boot_id, feedback->sample_time_us,
                                       feedback->rotation_rad, feedback->suction,
                                       feedback->last_applied_sequence, feedback->status));
      }
      return result;
    })
    .def("consume_drive", [](FrameDecoder &decoder, const std::string &bytes) {
      py::list result;
      for (const auto &message : decoder.consume(
             reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size())) {
        if (const auto *feedback = std::get_if<DriveFeedback>(&message))
          result.append(py::make_tuple(feedback->boot_id, feedback->sample_time_us,
                                       feedback->left_wheel_position_rad,
                                       feedback->right_wheel_position_rad,
                                       feedback->left_wheel_speed_radps,
                                       feedback->right_wheel_speed_radps,
                                       feedback->last_applied_sequence, feedback->status));
      }
      return result;
    })
    .def("consume_imu", [](FrameDecoder &decoder, const std::string &bytes) {
      py::list result;
      for (const auto &message : decoder.consume(
             reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size())) {
        if (const auto *feedback = std::get_if<ImuFeedback>(&message))
          result.append(py::make_tuple(feedback->boot_id, feedback->sample_time_us,
                                       feedback->angular_velocity_x_radps,
                                       feedback->angular_velocity_y_radps,
                                       feedback->angular_velocity_z_radps,
                                       feedback->linear_acceleration_x_mps2,
                                       feedback->linear_acceleration_y_mps2,
                                       feedback->linear_acceleration_z_mps2));
      }
      return result;
    })
    .def("consume_replies", [](FrameDecoder &decoder, const std::string &bytes) {
      py::list result;
      for (const auto &message : decoder.consume(
             reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size())) {
        const auto &reply = std::get<TimeSyncReply>(message);
        result.append(py::make_tuple(reply.id, reply.boot_id, reply.time_us));
      }
      return result;
    });

  py::class_<ClockSync>(module, "ClockSync")
    .def(py::init([](int64_t reply_timeout_ms, unsigned retries) {
           return ClockSync(std::chrono::milliseconds(reply_timeout_ms), retries);
         }),
         py::arg("reply_timeout_ms") = 100, py::arg("retries") = 3)
    .def("start", [](ClockSync &clock, int64_t sent) { return clock.start_request(rclcpp::Time(sent)).id; })
    .def("retry", [](ClockSync &clock, int64_t now) -> std::optional<uint32_t> {
      const auto request = clock.retry_if_due(rclcpp::Time(now));
      if (request) return request->id;
      return std::nullopt;
    })
    .def("pending", &ClockSync::awaiting_reply)
    .def("accept", [](ClockSync &clock, uint32_t id, uint32_t boot, uint64_t tick, int64_t received) {
      clock.accept_reply({id, boot, tick}, rclcpp::Time(received), rclcpp::get_logger("test"));
    })
    .def("convert", [](ClockSync &clock, uint32_t boot, uint64_t tick, int64_t now) {
      auto result = clock.to_ros_time(boot, tick, rclcpp::Time(now));
      return py::make_tuple(result.stamp ? py::cast(result.stamp->nanoseconds()) : py::none(),
                            result.request_sync);
    });
}
