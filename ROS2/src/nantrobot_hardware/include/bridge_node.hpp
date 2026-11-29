#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "clock_sync.hpp"
#include "protocol.hpp"
#include "serial_driver/serial_driver.hpp"

namespace nantrobot_hardware::mcu {

class McuBridgeNode : public rclcpp::Node {
public:
  McuBridgeNode();
  ~McuBridgeNode() override;

private:
  bool is_command_fresh(const rclcpp::Time &stamp,
                        std::chrono::milliseconds timeout) const;
  void receive_command(const geometry_msgs::msg::TwistStamped &command);
  void receive_gripper_target(const trajectory_msgs::msg::JointTrajectory &command);
  void receive_suction_command(const std_msgs::msg::Bool &command);
  void send_drive_command();
  void send_gripper_command();
  void read_serial();
  bool configure_serial();
  void open_serial();
  void disconnect_serial(const char *reason);
  void request_time_sync();
  std::optional<rclcpp::Time> sample_stamp(std::uint32_t boot_id, std::uint64_t time_us);
  void write_frame(Frame remaining);
  bool feedback_fresh() const;
  bool gripper_feedback_fresh() const;
  bool gripper_available() const;
  bool drive_available() const;
  void publish_diagnostics();
  void publish_drive_feedback(const DriveFeedback &feedback);
  void publish_gripper_feedback(const GripperFeedback &feedback);
  void publish_imu_feedback(const ImuFeedback &feedback);

  struct Settings {
    std::uint8_t protocol_version;
    std::chrono::nanoseconds command_period;
    std::chrono::milliseconds command_timeout;
    std::chrono::milliseconds gripper_command_timeout;
    std::chrono::milliseconds feedback_timeout;
    std::chrono::milliseconds gripper_feedback_timeout;
    std::chrono::milliseconds sync_timeout;
    std::string imu_frame, left_joint, right_joint;
    std::string gripper_lift_joint, gripper_rotation_joint;
    std::string cmd_topic, gripper_topic, suction_topic, suction_state_topic;
    std::string joint_topic, imu_topic;
    std::string serial_by_id;
    drivers::serial_driver::SerialPortConfig serial_config;
  };

  Settings load_settings();
  const Settings settings;
  FrameEncoder encoder;
  FrameDecoder decoder;
  ClockSync clock_sync;

  drivers::common::IoContext io_context{0};
  drivers::serial_driver::SerialDriver serial{this->io_context};

  std::optional<rclcpp::Time> connected_since;
  bool feedback_timeout_reported = false;
  bool gripper_feedback_timeout_reported = false;
  std::optional<DriveFeedback> last_feedback;
  std::optional<GripperFeedback> last_gripper_feedback;
  std::chrono::steady_clock::time_point feedback_received_at;
  std::chrono::steady_clock::time_point gripper_feedback_received_at;
  rclcpp::Time commands_since{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics;
  std::uint32_t command_sequence = 0;
  std::uint32_t gripper_sequence = 0;

  std::optional<geometry_msgs::msg::TwistStamped> latest_command;
  struct GripperTarget {
    rclcpp::Time stamp;
    float height_m;
    float rotation_rad;
  };
  std::optional<GripperTarget> latest_gripper_target;
  std::optional<bool> suction_on;

  std::chrono::steady_clock::time_point command_received_at;
  std::chrono::steady_clock::time_point gripper_command_received_at;
  rclcpp::TimerBase::SharedPtr command_timer;
  rclcpp::TimerBase::SharedPtr serial_read_timer;
  rclcpp::TimerBase::SharedPtr time_sync_timer;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr
      command_subscription;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr
      gripper_command_subscription;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr suction_command_subscription;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr
      joint_state_publisher;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr suction_state_publisher;
};

} // namespace nantrobot_hardware::mcu
