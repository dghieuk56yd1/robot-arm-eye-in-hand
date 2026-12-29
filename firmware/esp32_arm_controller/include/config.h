#pragma once
#include <Arduino.h>

// ---------------- Serial link to PC (ros2_control hardware interface) ----------------
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t CMD_TIMEOUT_MS = 500;   // watchdog: no J for this long -> freeze at current position

// ---------------- WiFi link to PC, for use without the USB cable ----------------
// No router needed. With a Raspberry Pi the ESP32 joins the network that the Pi opens (scripts/_hotspot.sh); if there
// is none, it opens one of its own for a laptop to join (scripts/_wifi.sh). The scripts read names and password here.
constexpr char PI_WIFI_NAME[] = "robot-pi";
constexpr char WIFI_NAME[] = "robot-arm";
constexpr char WIFI_PASSWORD[] = "robot-arm-2026";  // of both; 8 characters or more; flash again after a change
constexpr int WIFI_CHANNEL = 6;                     // of both; 1, 6 or 11: the one with the fewest other networks
constexpr uint16_t WIFI_PORT = 4210;                // UDP

// ---------------- Servo pulses (straight from the ESP32, no PCA9685) ----------------
// Signal wires go straight to ESP32 GPIOs. Servo V+ comes from the 5 V supply,
// NOT from the ESP32 3V3/USB rail; all grounds common.
constexpr int SERVO_FREQ_HZ = 50;

// ---------------- HC-SR04 ----------------
// Module powered from 3V3: ECHO goes straight to the pin. If powered from 5 V, add a 1k / 2k divider.
constexpr int US_TRIG_PIN = 4;
constexpr int US_ECHO_PIN = 18;
constexpr uint32_t US_PERIOD_MS = 50;      // 20 Hz
constexpr float US_MAX_RANGE_M = 2.0f;
constexpr float US_MIN_RANGE_M = 0.02f;

// ---------------- Joints ----------------
// Order MUST match the ros2_control joint order in arm.ros2_control.xacro:
// joint1 base_yaw, joint2 shoulder, joint3 elbow, joint4 wrist_roll, joint5 wrist_pitch, gripper_joint
constexpr int NUM_JOINTS = 6;
constexpr int GRIPPER = 5;

struct ServoCal {
  uint8_t pin;          // ESP32 GPIO (PWM-capable output; avoid 0,2,12,15,34-39,6-11)
  float zero_deg;       // servo angle (deg) when joint = 0 rad
  float dir;            // +1 / -1
  float min_deg;        // mechanical limit (servo deg)
  float max_deg;
  uint16_t min_us;      // pulse at 0 deg
  uint16_t max_us;      // pulse at 180 deg
  float max_speed_dps;  // rate limit (servo deg / s)
};

// Servos: MG996R on joint1-3, MG90S on joint4, joint5, gripper. Calibrated on the real arm with
// tools/arm_cli.py (setzero, flip, scale, open, close); flash again after a change.
constexpr ServoCal SERVOS[NUM_JOINTS] = {
  // pin zero  dir   min   max   min_us max_us speed
  { 13,  88.0f,  1.0f,   0.0f, 180.0f, 500, 2500,  90.0f },  // joint1 base yaw     MG996R
  { 14, 101.0f, -1.0f,   0.0f, 180.0f, 612, 2377,  60.0f },  // joint2 shoulder     MG996R
  { 27,  35.0f,  1.0f,   0.0f, 180.0f, 667, 2381,  90.0f },  // joint3 elbow        MG996R
  { 26,  85.0f,  1.0f,   0.0f, 180.0f, 500, 2500, 120.0f },  // joint4 wrist roll   MG90S
  { 25, 140.0f, -1.0f,   0.0f, 180.0f, 500, 2500, 120.0f },  // joint5 wrist pitch  MG90S
  { 33,  90.0f, -1.0f,  20.0f,  90.0f, 500, 2500, 180.0f },  // gripper             MG90S (0 = open)
};
