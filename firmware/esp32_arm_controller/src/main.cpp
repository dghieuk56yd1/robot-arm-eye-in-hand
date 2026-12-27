// ESP32 arm controller: servos on ESP32 GPIO PWM (LEDC via ESP32Servo) + HC-SR04, ASCII serial protocol.
//
// PC -> ESP32:  "J,<q1>,<q2>,<q3>,<q4>,<q5>,<q6>\n"   joint targets in rad
//               "P\n"                                  ping
//               "H\n"                                  hold: freeze at current pose, ignore J until E
//               "E\n"                                  enable: accept J again (re-attaches servos)
//               "D\n"                                  detach: stop PWM, servos go limp (arm may drop!)
// Watchdog: after the first J, if no J arrives for CMD_TIMEOUT_MS the targets are frozen
// at the current (rate-limited) position, so a crashed PC stops the arm where it is.
// ESP32 -> PC:  "S,<q1>,...,<q6>\n"                    currently commanded joint positions (rad, after rate limit)
//               "R,<range_m>\n"                        ultrasonic range in m (-1 = invalid)
//               "K,<version>\n"                        pong with the version of this program
//               "B,<reason>\n"                         just booted (esp_reset_reason(): 1 power-on,
//                                                      3 software, 4 panic, 5-7 watchdog, 9 BROWNOUT)
// Boot pose: the last pose is kept in flash (NVS). Opening the serial port resets the ESP32;
// without this, every reset made the servos jump to the zero pose at full speed.
#include <Arduino.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <esp_system.h>
#include "config.h"
#include "motion.h"

constexpr int VERSION = 3;  // +1 with every change: tools/test_servo.py tells if the ESP32 still runs an old one

static Servo servos[NUM_JOINTS];
static Preferences prefs;
static float saved_deg[NUM_JOINTS];

static float target_deg[NUM_JOINTS];
static float current_deg[NUM_JOINTS];
static float vel_dps[NUM_JOINTS];  // current speed of each joint (acceleration limit)

// The base carries the whole stretched arm: slower than config.h allows, or it whips and swings.
constexpr float BASE_MAX_DPS = 45.0f;
constexpr float BASE_ACC_DPS2 = 90.0f;
constexpr float JOINT_ACC_DPS2 = 240.0f;

// Live pose in RTC memory: usually survives a reset (not a power loss). Flash only holds the last
// SETTLED pose, so a reset in the middle of a move used to throw the arm back to where it started.
struct RtcPose { uint32_t magic; float deg[NUM_JOINTS]; uint32_t sum; };
RTC_NOINIT_ATTR static RtcPose rtc_pose;
constexpr uint32_t RTC_MAGIC = 0xA53C0FF1;
static uint32_t last_cmd_ms = 0;
static bool cmd_seen = false;     // watchdog armed after the first J
static bool holding = false;      // set by H (ros2_control on_deactivate)
static bool attached = false;
static bool wd_tripped = false;
constexpr uint32_t STEP_US = 1000000 / SERVO_FREQ_HZ;
static uint32_t next_step_us = 0;

// ---------------- servo helpers ----------------
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static float rad_to_servo_deg(int i, float rad) {
  const ServoCal &c = SERVOS[i];
  return clampf(c.zero_deg + c.dir * rad * 180.0f / PI, c.min_deg, c.max_deg);
}

static float servo_deg_to_rad(int i, float deg) {
  const ServoCal &c = SERVOS[i];
  return (deg - c.zero_deg) / c.dir * PI / 180.0f;
}

static void attach_all() {
  if (attached) return;
  for (int i = 0; i < NUM_JOINTS; ++i) {
    servos[i].setPeriodHertz(SERVO_FREQ_HZ);
    servos[i].attach(SERVOS[i].pin, SERVOS[i].min_us, SERVOS[i].max_us);
  }
  // The library starts with 10 bit pulses: steps of 19.5 us = 2 deg, the arm moved like on stairs and shook.
  // 16 bit: 0.03 deg. Only works after attach(), and for all servos before the first pulse (shared timers).
  for (int i = 0; i < NUM_JOINTS; ++i) servos[i].setTimerWidth(16);
  next_step_us = micros() + STEP_US / 2;  // the pulses start now: step halfway between two of them
  attached = true;
}

static void detach_all() {
  for (int i = 0; i < NUM_JOINTS; ++i) {
    servos[i].release();  // pulse length 0, so that attach_all() starts without a wrong pulse
    servos[i].detach();
  }
  attached = false;
}

static void freeze_targets() {
  for (int i = 0; i < NUM_JOINTS; ++i) { target_deg[i] = current_deg[i]; vel_dps[i] = 0; }
}

static void write_servo(int i, float deg) {
  const ServoCal &c = SERVOS[i];
  // The arm was calibrated with 10 bit pulses, which were rounded down by 10 us on average.
  const float us = c.min_us + (c.max_us - c.min_us) * deg / 180.0f - 10.0f;
  servos[i].writeMicroseconds((int)us);
}

// ---------------- HC-SR04 (pulseIn, same as the classic test sketch) ----------------
// The interrupt version read -1 on this module while a plain pulseIn sketch worked.
// pulseIn blocks at most US_ECHO_TIMEOUT_US (~15 ms): started right after a servo step it is over
// before the next one (20 ms). The UART buffers incoming J lines meanwhile.
constexpr uint32_t US_ECHO_TIMEOUT_US = 15000;  // 15 ms ~ 2.5 m

static float range_hist[3] = {-1, -1, -1};
static uint8_t range_idx = 0;

static float median3(float a, float b, float c) {
  return max(min(a, b), min(max(a, b), c));
}

static void ultrasonic_update() {
  static uint32_t last_trig_ms = 0;
  const uint32_t now = millis();
  if (now - last_trig_ms < US_PERIOD_MS) return;

  last_trig_ms = now;

  digitalWrite(US_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(US_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG_PIN, LOW);
  const unsigned long width_us = pulseIn(US_ECHO_PIN, HIGH, US_ECHO_TIMEOUT_US);  // 0 = timeout

  float r = -1.0f;
  if (width_us > 0) {
    r = width_us * 343.0f / 2.0f / 1e6f;
    if (r < US_MIN_RANGE_M || r > US_MAX_RANGE_M) r = -1.0f;
  }
  range_hist[range_idx] = r;
  range_idx = (range_idx + 1) % 3;
  Serial.printf("R,%.3f\n", median3(range_hist[0], range_hist[1], range_hist[2]));
}

// ---------------- boot pose (RTC memory, then flash) ----------------
static uint32_t rtc_sum(const RtcPose &p) {
  uint32_t w[NUM_JOINTS], sum = p.magic;
  memcpy(w, p.deg, sizeof(w));
  for (int i = 0; i < NUM_JOINTS; ++i) sum = sum * 31u + w[i];
  return sum;
}

static void rtc_store() {
  rtc_pose.magic = RTC_MAGIC;
  memcpy(rtc_pose.deg, current_deg, sizeof(rtc_pose.deg));
  rtc_pose.sum = rtc_sum(rtc_pose);
}

static void save_pose(bool force) {
  float diff = 0;
  for (int i = 0; i < NUM_JOINTS; ++i) diff = max(diff, fabsf(current_deg[i] - saved_deg[i]));
  if (!force && diff < 1.0f) return;  // limit flash writes
  prefs.putBytes("pose", current_deg, sizeof(current_deg));
  memcpy(saved_deg, current_deg, sizeof(saved_deg));
}

static void pose_save_update() {
  // save a settled pose every 2 s (only if it changed): after a reset the arm resumes from it
  static uint32_t last_ms = 0;
  const uint32_t now = millis();
  if (now - last_ms < 2000) return;
  last_ms = now;
  // Only when the arm has stood still for 2 s: a flash write stalls the loop, and slow streamed
  // moves (IBVS, MoveIt) keep target ~ current, so checking that alone wrote in mid-motion.
  static float last_deg[NUM_JOINTS];
  bool still = true;
  for (int i = 0; i < NUM_JOINTS; ++i) {
    if (fabsf(current_deg[i] - last_deg[i]) > 0.05f || fabsf(target_deg[i] - current_deg[i]) > 0.05f) still = false;
    last_deg[i] = current_deg[i];
  }
  if (still) save_pose(false);
}

// ---------------- serial protocol ----------------
static char line_buf[128];
static size_t line_len = 0;

static void handle_line(char *line) {
  switch (line[0]) {
    case 'P': Serial.printf("K,%d\n", VERSION); return;
    case 'H': holding = true; freeze_targets(); save_pose(true); return;
    case 'E': holding = false; attach_all(); last_cmd_ms = millis(); return;
    case 'D': freeze_targets(); save_pose(true); detach_all(); return;
    default: break;
  }
  if (line[0] != 'J' || line[1] != ',' || holding) return;

  float q[NUM_JOINTS];
  int n = 0;
  char *save = nullptr;
  for (char *tok = strtok_r(line + 2, ",", &save); tok && n < NUM_JOINTS;
       tok = strtok_r(nullptr, ",", &save)) {
    q[n++] = atof(tok);
  }
  if (n != NUM_JOINTS) return;  // malformed -> ignore
  for (int i = 0; i < NUM_JOINTS; ++i) target_deg[i] = rad_to_servo_deg(i, q[i]);
  last_cmd_ms = millis();
  cmd_seen = true;
  wd_tripped = false;
  attach_all();
}

static void serial_update() {
  while (Serial.available()) {
    const char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (line_len > 0) {
        line_buf[line_len] = '\0';
        handle_line(line_buf);
        line_len = 0;
      }
    } else if (line_len < sizeof(line_buf) - 1) {
      line_buf[line_len++] = ch;
    } else {
      line_len = 0;  // overflow -> drop line
    }
  }
}

// ---------------- motion (rate limited) ----------------
// One step per servo pulse (20 ms), at even times. With the echo wait in between, the steps were up to
// 50 % too long or too short, and the arm shook while it moved. -> true right after a step
static bool servo_update() {
  const uint32_t now = micros();
  if ((int32_t)(now - next_step_us) < 0) return false;
  while ((int32_t)(now - next_step_us) >= 0) next_step_us += STEP_US;

  if (!attached) return true;
  for (int i = 0; i < NUM_JOINTS; ++i) {
    const float vmax = i == 0 ? min(SERVOS[i].max_speed_dps, BASE_MAX_DPS) : SERVOS[i].max_speed_dps;
    const float acc = i == 0 ? BASE_ACC_DPS2 : JOINT_ACC_DPS2;
    for (int k = 0; k < 2; ++k) smooth_step(target_deg[i], vmax, acc, STEP_US / 2e6f, current_deg[i], vel_dps[i]);
    write_servo(i, current_deg[i]);
  }
  rtc_store();
  return true;
}

static void state_update() {
  static uint32_t last_ms = 0;
  const uint32_t now = millis();
  if (now - last_ms < 20) return;  // 50 Hz
  last_ms = now;
  Serial.print("S");
  for (int i = 0; i < NUM_JOINTS; ++i) Serial.printf(",%.4f", servo_deg_to_rad(i, current_deg[i]));
  Serial.print("\n");
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  // ESP32Servo uses the LEDC timers; reserve all 4 so each servo gets a channel.
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  // start from the pose saved before the reset (the servos did not move), else the zero pose
  prefs.begin("arm", false);
  float boot[NUM_JOINTS];
  bool have = prefs.getBytes("pose", boot, sizeof(boot)) == sizeof(boot);
  if (esp_reset_reason() != ESP_RST_POWERON && rtc_pose.magic == RTC_MAGIC &&
      rtc_pose.sum == rtc_sum(rtc_pose)) {
    memcpy(boot, rtc_pose.deg, sizeof(boot));  // where the arm really was at the reset
    have = true;
  }
  for (int i = 0; i < NUM_JOINTS; ++i) {
    const float zero = rad_to_servo_deg(i, 0.0f);
    float d = (have && !isnan(boot[i])) ? clampf(boot[i], SERVOS[i].min_deg, SERVOS[i].max_deg) : zero;
    target_deg[i] = current_deg[i] = saved_deg[i] = d;
  }
  attach_all();
  for (int i = 0; i < NUM_JOINTS; ++i) {
    write_servo(i, current_deg[i]);
    delay(150);  // stagger start-up to limit inrush current on the 5 V rail
  }

  pinMode(US_TRIG_PIN, OUTPUT);
  pinMode(US_ECHO_PIN, INPUT);
  digitalWrite(US_TRIG_PIN, LOW);
  // tell the PC why we (re)started: a brownout here means the 5 V rail sagged under servo load
  Serial.printf("B,%d\n", (int)esp_reset_reason());
}

void loop() {
  serial_update();
  if (cmd_seen && !wd_tripped && millis() - last_cmd_ms > CMD_TIMEOUT_MS) {
    freeze_targets();  // PC silent: stop where we are (servos keep holding torque)
    save_pose(true);
    wd_tripped = true;
  }
  if (servo_update()) ultrasonic_update();
  state_update();
  pose_save_update();
}
