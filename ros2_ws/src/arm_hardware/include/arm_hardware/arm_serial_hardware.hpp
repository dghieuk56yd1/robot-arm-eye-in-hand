#pragma once

#include <netinet/in.h>

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.h"
#include "sensor_msgs/msg/range.hpp"

namespace arm_hardware
{

/// The ESP32 on a USB cable (serial_port = "/dev/tty...") or on WiFi (serial_port = its IP address: the same
/// lines in UDP packets). Protocol (see firmware/esp32_arm_controller/src/main.cpp):
///   PC -> ESP32: "J,q1,...,qN\n"   joint targets [rad]
///   ESP32 -> PC: "S,q1,...,qN\n"   commanded positions after rate limiting [rad]
///                "R,range\n"       HC-SR04 range [m], -1 = invalid
///                "G,ms\n"          longest wait for a "J" in the last second
///   on_activate sends "E" (accept commands), on_deactivate sends "H" (freeze at current pose).
/// Hobby servos have no encoder: "S" is the best available state estimate.
/// read()/write() run in the control loop: fixed-size buffers only, no heap allocation.
class ArmSerialHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(ArmSerialHardware)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr size_t kRxBufSize = 1024;
  static constexpr size_t kMaxVals = 16;

  bool open_port();
  void close_port();
  bool send_raw(const char * data, size_t len);
  bool caught_up() const;
  void handle_line(const char * line, const rclcpp::Time & time);

  std::string port_;
  int baud_{115200};
  int fd_{-1};
  bool wifi_{false};
  sockaddr_in esp_address_{};
  std::array<char, kRxBufSize> rx_buf_{};
  size_t rx_len_{0};
  rclcpp::Clock::SharedPtr log_clock_;

  std::vector<double> hw_cmd_pos_;
  std::vector<double> hw_state_pos_;
  std::vector<double> hw_state_vel_;
  std::vector<double> esp_pos_;  // positions reported by the ESP32
  bool active_{false};
  std::vector<double> prev_state_pos_;
  bool got_state_{false};
  double last_state_s_{0.0};  // time of the last "S" line (seconds), to detect a dead link
  bool lost_{false};          // the link was dead and the arm has not caught up with the commands yet
  double active_since_s_{0.0};
  double since_tx_s_{0.0};    // time since the last "J" line

  // ultrasonic publisher (hardware plugins have no node of their own)
  std::string range_topic_;
  std::string range_frame_;
  rclcpp::Node::SharedPtr range_node_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::Range>> rt_range_pub_;
};

}  // namespace arm_hardware
