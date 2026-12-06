#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nantrobot_interfaces/action/rotate_gripper.hpp"
#include "nantrobot_interfaces/srv/set_suction.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"

#include "clock_sync.hpp"
#include "protocol.hpp"
#include "serial_driver/serial_driver.hpp"

namespace nantrobot_hardware::mcu {

class McuBridgeNode : public rclcpp::Node {
public:
  McuBridgeNode();
  ~McuBridgeNode() override;

private:
  using RotateGripper = nantrobot_interfaces::action::RotateGripper;
  using GripperGoalHandle = rclcpp_action::ServerGoalHandle<RotateGripper>;
  using SetSuction = nantrobot_interfaces::srv::SetSuction;

  bool is_command_fresh(const rclcpp::Time &stamp,
                        std::chrono::milliseconds timeout) const;
  void receive_command(const geometry_msgs::msg::TwistStamped &command);
  rclcpp_action::GoalResponse receive_gripper_goal(const RotateGripper::Goal &goal) const;
  void accept_gripper_goal(const std::shared_ptr<GripperGoalHandle> &handle);
  void finish_gripper_goal(std::uint8_t code, const std::string &reason);
  void receive_suction_request(const std::shared_ptr<rmw_request_id_t> &header,
                               const SetSuction::Request &request);
  void answer_suction_request(std::size_t cup, bool success, const std::string &message);
  void reset_gripper(const std::string &reason);
  void receive_game_lock(bool locked);
  void send_drive_command();
  void send_gripper_command();
  void read_serial();
  bool configure_serial();
  void open_serial();
  void disconnect_serial(const char *reason);
  void request_time_sync();
  std::optional<rclcpp::Time> sample_stamp(std::uint32_t boot_id, std::uint64_t time_us);
  void write_frame(Frame remaining);
  bool drive_feedback_fresh() const;
  bool gripper_feedback_fresh() const;
  bool imu_feedback_fresh() const;
  const char *drive_fault() const;
  const char *imu_fault() const;
  const char *gripper_fault() const;
  const char *sync_fault() const;
  void publish_faults();
  bool drive_available() const;
  void publish_diagnostics();
  void publish_drive_feedback(const DriveFeedback &feedback);
  void publish_gripper_feedback(const GripperFeedback &feedback);
  void publish_imu_feedback(const ImuFeedback &feedback);

  struct Settings {
    std::uint8_t protocol_version;
    std::chrono::nanoseconds drive_command_period;
    std::chrono::nanoseconds gripper_command_period;
    std::chrono::milliseconds cmd_vel_timeout;
    std::chrono::milliseconds drive_feedback_timeout;
    std::chrono::milliseconds gripper_feedback_timeout;
    std::chrono::milliseconds imu_feedback_timeout;
    std::chrono::milliseconds gripper_goal_timeout;
    std::chrono::milliseconds suction_confirm_timeout;
    std::chrono::nanoseconds sync_request_period;
    std::chrono::nanoseconds fault_period;
    std::chrono::milliseconds sync_reply_timeout;
    unsigned sync_request_retries;
    double gripper_goal_tolerance;
    std::string imu_frame, left_joint, right_joint, gripper_rotation_joint;
    std::string cmd_topic, rotate_action, suction_service, suction_namespace;
    std::string joint_topic, imu_topic, fault_namespace, game_lock_topic;
    std::string serial_device;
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
  bool drive_feedback_timeout_reported = false;
  bool gripper_feedback_timeout_reported = false;
  bool imu_feedback_timeout_reported = false;
  // Unset until the first IMU sample is published on this connection.
  std::optional<std::chrono::steady_clock::time_point> imu_feedback_received_at;
  std::optional<DriveFeedback> last_drive_feedback;
  std::optional<GripperFeedback> last_gripper_feedback;
  std::chrono::steady_clock::time_point drive_feedback_received_at;
  std::chrono::steady_clock::time_point gripper_feedback_received_at;
  rclcpp::Time commands_since{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics;
  std::uint32_t drive_sequence = 0;
  std::uint32_t gripper_sequence = 0;

  std::optional<geometry_msgs::msg::TwistStamped> latest_command;
  std::chrono::steady_clock::time_point command_received_at;

  std::optional<float> gripper_target;
  struct GripperGoal {
    std::shared_ptr<GripperGoalHandle> handle;
    double tolerance;
    std::chrono::steady_clock::time_point deadline;
  };
  std::optional<GripperGoal> gripper_goal;
  // Locked until released: control's startup lock may arrive before this subscribes.
  bool game_locked = true;
  // Cups switched through SetSuction. Other cups keep the state the MCU reports.
  std::array<std::optional<bool>, suction_cups> suction_on;
  struct SuctionRequest {
    std::shared_ptr<rmw_request_id_t> header;
    bool on;
    std::chrono::steady_clock::time_point deadline;
  };
  std::array<std::optional<SuctionRequest>, suction_cups> suction_requests;

  rclcpp::TimerBase::SharedPtr drive_timer;
  rclcpp::TimerBase::SharedPtr gripper_timer;
  rclcpp::TimerBase::SharedPtr serial_read_timer;
  rclcpp::TimerBase::SharedPtr time_sync_timer;
  rclcpp::TimerBase::SharedPtr status_timer;  // diagnostics and reconnect, every second
  rclcpp::TimerBase::SharedPtr fault_timer;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr
      command_subscription;
  rclcpp_action::Server<RotateGripper>::SharedPtr rotate_action_server;
  rclcpp::Service<SetSuction>::SharedPtr suction_service;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr game_lock_subscription;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr
      joint_state_publisher;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher;
  std::array<rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr, suction_cups>
      suction_state_publishers;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr drive_fault_publisher;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr imu_fault_publisher;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gripper_fault_publisher;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr sync_fault_publisher;
};

} // namespace nantrobot_hardware::mcu
