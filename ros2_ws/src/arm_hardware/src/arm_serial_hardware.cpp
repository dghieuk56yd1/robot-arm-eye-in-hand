#include "arm_hardware/arm_serial_hardware.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace arm_hardware
{
namespace
{
const rclcpp::Logger LOGGER = rclcpp::get_logger("ArmSerialHardware");
constexpr double kTxPeriod = 0.02;  // s between two "J" lines: one per servo pulse, whatever the controller rate
constexpr uint16_t kWifiPort = 4210;  // WIFI_PORT in the firmware's config.h
constexpr double kLost = 0.3;       // s without an "S" line (normal: 0.02): the ESP32 does not hear us either

speed_t to_speed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B115200;
  }
}
}  // namespace

hardware_interface::CallbackReturn ArmSerialHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  auto param = [&](const std::string & key, const std::string & def) {
    auto it = info_.hardware_parameters.find(key);
    return it == info_.hardware_parameters.end() ? def : it->second;
  };
  port_ = param("serial_port", "/dev/ttyUSB0");
  wifi_ = port_.empty() || port_[0] != '/';
  baud_ = std::stoi(param("baud_rate", "115200"));
  range_topic_ = param("range_topic", "/ultrasonic/range");
  range_frame_ = param("range_frame_id", "ultrasonic_link");

  log_clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  if (info_.joints.size() > kMaxVals) {
    RCLCPP_FATAL(LOGGER, "At most %zu joints supported", kMaxVals);
    return CallbackReturn::ERROR;
  }

  const size_t n = info_.joints.size();
  hw_cmd_pos_.assign(n, 0.0);
  hw_state_pos_.assign(n, 0.0);
  hw_state_vel_.assign(n, 0.0);
  esp_pos_.assign(n, 0.0);
  prev_state_pos_.assign(n, 0.0);

  for (size_t i = 0; i < n; ++i) {
    const auto & joint = info_.joints[i];
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(LOGGER, "Joint '%s' needs exactly one 'position' command interface",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    for (const auto & si : joint.state_interfaces) {
      if (si.name == hardware_interface::HW_IF_POSITION && !si.initial_value.empty()) {
        hw_state_pos_[i] = hw_cmd_pos_[i] = std::stod(si.initial_value);
      }
    }
  }
  return CallbackReturn::SUCCESS;
}

bool ArmSerialHardware::open_port()
{
  if (wifi_) {
    esp_address_.sin_family = AF_INET;
    esp_address_.sin_port = htons(kWifiPort);
    if (inet_pton(AF_INET, port_.c_str(), &esp_address_.sin_addr) != 1) {
      RCLCPP_ERROR(LOGGER, "serial_port '%s' is neither a port (/dev/...) nor an IP address", port_.c_str());
      return false;
    }
    fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    if (fd_ < 0) {
      RCLCPP_ERROR(LOGGER, "Cannot open a UDP socket: %s", std::strerror(errno));
    }
    return fd_ >= 0;
  }
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    RCLCPP_ERROR(LOGGER, "Cannot open %s: %s", port_.c_str(), std::strerror(errno));
    return false;
  }
  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    RCLCPP_ERROR(LOGGER, "tcgetattr failed: %s", std::strerror(errno));
    close_port();
    return false;
  }
  cfmakeraw(&tty);
  cfsetispeed(&tty, to_speed(baud_));
  cfsetospeed(&tty, to_speed(baud_));
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CRTSCTS;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(LOGGER, "tcsetattr failed: %s", std::strerror(errno));
    close_port();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  return true;
}

bool ArmSerialHardware::send_raw(const char * data, size_t len)
{
  if (fd_ < 0) {
    return false;
  }
  if (wifi_) {  // no connect(): the laptop's address may change when it comes back to the WiFi
    // errors are no news here: without WiFi there is no answer either, and read() tells that
    return ::sendto(fd_, data, len, 0, reinterpret_cast<const sockaddr *>(&esp_address_),
             sizeof(esp_address_)) >= 0;
  }
  const ssize_t w = ::write(fd_, data, len);
  if (w < 0 && errno != EAGAIN) {
    RCLCPP_ERROR_THROTTLE(LOGGER, *log_clock_, 2000, "Serial write failed: %s", std::strerror(errno));
    return false;
  }
  return true;
}

void ArmSerialHardware::close_port()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

hardware_interface::CallbackReturn ArmSerialHardware::on_configure(const rclcpp_lifecycle::State &)
{
  if (!open_port()) {
    return CallbackReturn::ERROR;
  }
  if (!wifi_) {  // ESP32 resets when the port opens (DTR); give it time to boot.
    usleep(2000 * 1000);
    tcflush(fd_, TCIFLUSH);
  }

  range_node_ = std::make_shared<rclcpp::Node>("arm_hardware_range");
  range_pub_ = range_node_->create_publisher<sensor_msgs::msg::Range>(
    range_topic_, rclcpp::SensorDataQoS());
  rt_range_pub_ = std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::Range>>(
    range_pub_);
  auto & m = rt_range_pub_->msg_;
  m.header.frame_id = range_frame_;
  m.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
  m.field_of_view = 0.26f;  // ~15 deg
  m.min_range = 0.02f;
  m.max_range = 2.0f;

  if (wifi_) {
    RCLCPP_INFO(LOGGER, "ESP32 over WiFi: %s", port_.c_str());
  } else {
    RCLCPP_INFO(LOGGER, "Opened %s @ %d", port_.c_str(), baud_);
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmSerialHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  rt_range_pub_.reset();
  range_pub_.reset();
  range_node_.reset();
  close_port();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmSerialHardware::on_activate(const rclcpp_lifecycle::State &)
{
  // Wait briefly for the first state line so controllers start from the real pose.
  const int tries = wifi_ ? 500 : 200;  // of 10 ms
  for (int i = 0; i < tries && !got_state_; ++i) {
    if (i == 0 || (wifi_ && i % 10 == 0)) {  // WiFi loses a line now and then
      send_raw("E\nP\n", 4);  // ESP32: accept joint commands again; tell the firmware version
    }
    read(rclcpp::Clock().now(), rclcpp::Duration(0, 0));
    usleep(10 * 1000);
  }
  if (!got_state_ && wifi_) {
    RCLCPP_ERROR(LOGGER, "The ESP32 does not answer over WiFi (%s)", port_.c_str());
    return CallbackReturn::ERROR;
  }
  if (!got_state_) {
    RCLCPP_WARN(LOGGER, "No state from ESP32 yet, starting from initial values");
  }
  if (got_state_) {
    hw_state_pos_ = esp_pos_;
  }
  hw_cmd_pos_ = hw_state_pos_;
  prev_state_pos_ = hw_state_pos_;
  active_ = true;
  active_since_s_ = rclcpp::Clock().now().seconds();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmSerialHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  // Freeze the arm where it is. We deliberately do NOT cut PWM ("D"): limp MG996R joints
  // would let the arm fall under gravity.
  const bool sent = send_raw("H\n", 2);
  if (!sent && !wifi_) {
    RCLCPP_ERROR(LOGGER, "Could not send HOLD to ESP32");
    return CallbackReturn::ERROR;
  }
  for (int i = 0; wifi_ && i < 4; ++i) {  // in case one gets lost; without any the watchdog stops the arm
    usleep(20 * 1000);
    send_raw("H\n", 2);
  }
  RCLCPP_INFO(LOGGER, "Arm held at current pose");
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ArmSerialHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_state_pos_[i]);
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_state_vel_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> ArmSerialHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_cmd_pos_[i]);
  }
  return out;
}

void ArmSerialHardware::handle_line(const char * line, const rclcpp::Time & time)
{
  if (line[0] == 'K') {  // "K,<version>", before version 3 only "K"
    RCLCPP_INFO(LOGGER, "ESP32 firmware version %d", line[1] == ',' ? std::atoi(line + 2) : 0);
    return;
  }
  if (line[0] == '\0' || line[1] != ',') {
    return;
  }
  std::array<double, kMaxVals> vals{};
  size_t n = 0;
  const char * p = line + 2;
  while (*p != '\0') {
    if (n >= kMaxVals) {
      return;
    }
    char * end = nullptr;
    const double v = std::strtod(p, &end);
    if (end == p) {
      return;  // not a number
    }
    vals[n++] = v;
    if (*end == ',') {
      p = end + 1;
    } else if (*end == '\0') {
      break;
    } else {
      return;  // garbage
    }
  }

  if (line[0] == 'S' && n == hw_state_pos_.size()) {
    for (size_t i = 0; i < n; ++i) {
      esp_pos_[i] = vals[i];
    }
    got_state_ = true;
    last_state_s_ = time.seconds();
  } else if (line[0] == 'G' && n == 1) {
    if (wifi_ && active_ && vals[0] > 250.0 && vals[0] < 1000.0 && time.seconds() - active_since_s_ > 2.0) {
      RCLCPP_WARN_THROTTLE(LOGGER, *log_clock_, 2000,
        "Weak or busy WiFi: the ESP32 had to wait %.0f ms for a command (normal: 20)", vals[0]);
    }
  } else if (line[0] == 'B' && n == 1 && (active_ || !wifi_)) {  // over WiFi B also comes at the first contact
    const int r = static_cast<int>(vals[0]);
    const char * why = r == 1 ? "power-on / USB reconnect" : r == 9 ? "BROWNOUT: 5 V sagged under servo load"
                     : r == 3 ? "software reset" : r == 4 ? "crash (panic)"
                     : (r >= 5 && r <= 7) ? "watchdog" : r == 2 ? "reset pin / serial port opened" : "other";
    RCLCPP_ERROR(LOGGER, "ESP32 rebooted (reason %d: %s). The arm resumed from its last saved pose.", r, why);
  } else if (line[0] == 'R' && n == 1 && rt_range_pub_) {
    if (rt_range_pub_->trylock()) {
      auto & m = rt_range_pub_->msg_;
      m.header.stamp = time;
      m.range = vals[0] < 0.0 ? std::numeric_limits<float>::infinity() : static_cast<float>(vals[0]);
      rt_range_pub_->unlockAndPublish();
    }
  }
}

bool ArmSerialHardware::caught_up() const
{
  for (size_t i = 0; i < esp_pos_.size(); ++i) {
    if (std::fabs(esp_pos_[i] - hw_cmd_pos_[i]) > 0.1) {
      return false;
    }
  }
  return true;
}

hardware_interface::return_type ArmSerialHardware::read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (fd_ < 0) {
    return hardware_interface::return_type::ERROR;
  }
  // Non-blocking read (O_NONBLOCK, VMIN=VTIME=0) into a fixed buffer; parse complete lines.
  // Over WiFi one read() is one packet, which holds complete lines.
  while (true) {
    if (rx_len_ >= rx_buf_.size() - 1) {
      rx_len_ = 0;  // line too long / garbage: drop it
    }
    const ssize_t n = ::read(fd_, rx_buf_.data() + rx_len_, rx_buf_.size() - 1 - rx_len_);
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && !wifi_) {
      RCLCPP_ERROR_THROTTLE(LOGGER, *log_clock_, 2000,
        "Serial read failed on %s: %s (USB cable unplugged / loose?) -> restart robot_real.sh",
        port_.c_str(), std::strerror(errno));
      break;
    }
    if (n <= 0) {
      break;
    }
    rx_len_ += static_cast<size_t>(n);
  }
  size_t start = 0;
  for (size_t i = 0; i < rx_len_; ++i) {
    if (rx_buf_[i] == '\n' || rx_buf_[i] == '\r') {
      rx_buf_[i] = '\0';
      if (i > start) {
        handle_line(rx_buf_.data() + start, time);
      }
      start = i + 1;
    }
  }
  if (start > 0) {  // keep the incomplete tail
    std::memmove(rx_buf_.data(), rx_buf_.data() + start, rx_len_ - start);
    rx_len_ -= start;
  }

  const double silent = got_state_ ? time.seconds() - last_state_s_ : 0.0;
  if (silent > 1.0) {
    RCLCPP_ERROR_THROTTLE(LOGGER, *log_clock_, 2000,
      "No data from the ESP32 for %.1f s: %s. The arm does not follow commands.", silent,
      wifi_ ? "WiFi lost, or the ESP32 has no power" :
      "USB loose, ESP32 reset, or another program (arm_cli) has the port");
  }
  const bool was_lost = lost_;
  if (active_ && silent > kLost) {
    lost_ = true;
  } else if (lost_ && caught_up()) {
    lost_ = false;
    RCLCPP_WARN(LOGGER, "The ESP32 is back, the arm follows again");
  }

  // Hobby servos give no feedback: the ESP32 only echoes the commands ~0.1 s late. MoveIt Servo adds
  // its step to the reported position, so that delay made the arm 5x slower than commanded.
  // While active, report the command itself; before activation, what the ESP32 says.
  // Also what the ESP32 says while the link is dead, until the arm has caught up: the commands must not run
  // away from an arm that stands still.
  for (size_t i = 0; i < hw_state_pos_.size(); ++i) {
    if (!active_ || lost_) {
      if (got_state_) {
        hw_state_pos_[i] = esp_pos_[i];
      }
    } else if (std::isfinite(hw_cmd_pos_[i])) {
      hw_state_pos_[i] = hw_cmd_pos_[i];
    }
  }

  const double dt = period.seconds();
  for (size_t i = 0; i < hw_state_pos_.size(); ++i) {
    // (the step from the command to the ESP32's angle and back is no speed)
    hw_state_vel_[i] = dt > 0.0 && !lost_ && !was_lost ? (hw_state_pos_[i] - prev_state_pos_[i]) / dt : 0.0;
    prev_state_pos_[i] = hw_state_pos_[i];
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArmSerialHardware::write(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (fd_ < 0) {
    return hardware_interface::return_type::ERROR;
  }
  const double dt = period.seconds();
  since_tx_s_ += dt;
  if (since_tx_s_ < kTxPeriod - 0.5 * dt) {
    return hardware_interface::return_type::OK;
  }
  since_tx_s_ = std::min(since_tx_s_ - kTxPeriod, 0.5 * dt);
  char out[32 + kMaxVals * 16];
  size_t len = 0;
  if (wifi_) {  // the "E" of on_activate may have got lost, or the ESP32 may have started anew: say it every time
    out[len++] = 'E';
    out[len++] = '\n';
  }
  out[len++] = 'J';
  for (double q : hw_cmd_pos_) {
    if (!std::isfinite(q)) {
      return hardware_interface::return_type::OK;  // controller not ready yet
    }
    const int w = std::snprintf(out + len, sizeof(out) - len, ",%.4f", q);
    if (w <= 0 || static_cast<size_t>(w) >= sizeof(out) - len) {
      return hardware_interface::return_type::ERROR;
    }
    len += static_cast<size_t>(w);
  }
  out[len++] = '\n';
  send_raw(out, len);
  return hardware_interface::return_type::OK;
}

}  // namespace arm_hardware

PLUGINLIB_EXPORT_CLASS(arm_hardware::ArmSerialHardware, hardware_interface::SystemInterface)
