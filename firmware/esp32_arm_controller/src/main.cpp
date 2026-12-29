// ESP32 arm controller: servo pulses straight from the ESP32 (MCPWM) + HC-SR04, ASCII protocol over USB or WiFi.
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
//               "G,<ms>\n"                             longest wait for a J in the last second (normal: 20)
//               "B,<reason>\n"                         just booted (esp_reset_reason(): 1 power-on,
//                                                      3 software, 4 panic, 5-7 watchdog, 9 BROWNOUT)
// Without the USB cable the same lines go over WiFi, in UDP packets: see "the PC" below ("PC" is also the Pi).
// Boot pose: the last pose is kept in flash (NVS). Opening the serial port resets the ESP32;
// without this, every reset made the servos jump to the zero pose at full speed.
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <driver/mcpwm_prelude.h>
#include <esp_system.h>
#include "config.h"
#include "motion.h"

constexpr int VERSION = 7;  // +1 with every change: tools/test_servo.py tells if the ESP32 still runs an old one

static mcpwm_cmpr_handle_t pulse_len[NUM_JOINTS];
static mcpwm_gen_handle_t pulse_out[NUM_JOINTS];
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
static uint32_t last_j_ms = 0;
static uint32_t longest_wait_ms = 0;  // from one J to the next, since the last G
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

// Off: a pulse that has begun still gets its full length, then the servo is limp.
static void set_pulses(int i, bool on) {
  ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
      pulse_out[i], MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY,
                                                 on ? MCPWM_GEN_ACTION_HIGH : MCPWM_GEN_ACTION_LOW)));
}

// One timer for all servos, 1 tick = 1 us, a pulse every STEP_US. A new length counts from the next pulse on.
// Not the LEDC unit that the usual servo library takes: there the newer ESP32 cores wait until the last change
// is done, which takes two pulses. Every second step was lost and the arm moved at half its speed.
static void pulses_begin() {
  mcpwm_timer_config_t timer_cfg = {};
  timer_cfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  timer_cfg.resolution_hz = 1000000;
  timer_cfg.period_ticks = STEP_US;
  timer_cfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  mcpwm_timer_handle_t timer = nullptr;
  ESP_ERROR_CHECK(mcpwm_new_timer(&timer_cfg, &timer));

  mcpwm_oper_handle_t oper = nullptr;
  for (int i = 0; i < NUM_JOINTS; ++i) {
    if (i % 2 == 0) {  // one operator makes the pulses of two servos
      mcpwm_operator_config_t oper_cfg = {};
      ESP_ERROR_CHECK(mcpwm_new_operator(&oper_cfg, &oper));
      ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));
    }
    mcpwm_comparator_config_t cmpr_cfg = {};
    cmpr_cfg.flags.update_cmp_on_tez = true;
    ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &cmpr_cfg, &pulse_len[i]));
    mcpwm_generator_config_t gen_cfg = {};
    gen_cfg.gen_gpio_num = SERVOS[i].pin;
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &gen_cfg, &pulse_out[i]));
    set_pulses(i, false);
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        pulse_out[i], MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, pulse_len[i], MCPWM_GEN_ACTION_LOW)));
  }
  ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
  ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));
  next_step_us = micros() + STEP_US / 2;  // the pulses start now: step halfway between two of them
}

static void attach_all() {
  if (attached) return;
  for (int i = 0; i < NUM_JOINTS; ++i) set_pulses(i, true);
  attached = true;
}

static void detach_all() {
  for (int i = 0; i < NUM_JOINTS; ++i) set_pulses(i, false);
  attached = false;
}

static void freeze_targets() {
  for (int i = 0; i < NUM_JOINTS; ++i) { target_deg[i] = current_deg[i]; vel_dps[i] = 0; }
}

static void write_servo(int i, float deg) {
  const ServoCal &c = SERVOS[i];
  // The arm was calibrated with 10 bit pulses, which were rounded down by 10 us on average.
  const float us = c.min_us + (c.max_us - c.min_us) * deg / 180.0f - 10.0f;
  ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(pulse_len[i], (uint32_t)clampf(us, c.min_us, c.max_us)));
}

// ---------------- the PC: over USB, or over WiFi with the same lines in UDP packets ----------------
// UDP, not TCP: a lost J does not matter, the next one comes 20 ms later. TCP would hold that one back until the
// lost one has been sent again.
constexpr uint32_t WIFI_AFTER_MS = 4000;  // no command over USB for so long (also after the start): use the WiFi
constexpr uint32_t PI_LOOK_MS = 3000;     // on our own network without a PC: look this often for the Pi's network
constexpr uint32_t PI_GONE_MS = 8000;     // the Pi's network is away for so long: open our own
constexpr uint32_t PI_REFUSED_MS = 30000; // could not join it (other password?): leave it alone for so long
constexpr uint32_t PC_GONE_MS = 1000;     // a PC that is silent for so long has gone: another one may take over
constexpr size_t LINE_SIZE = 128;
struct Link { char line[LINE_SIZE]; size_t len; uint32_t last_ms; };  // last_ms: of the last command that came this way
static Link usb, wifi;
RTC_NOINIT_ATTR static uint32_t rtc_wifi;  // RTC_MAGIC: the last command came over WiFi
enum class Net { OFF, OWN, OF_PI };
static Net net = Net::OFF;
static uint32_t pi_ms = 0;       // last time that we were in the Pi's network, or began to join it
static uint32_t look_ms = 0;     // next time to look for it
static WiFiUDP udp;
static IPAddress pc_ip;
static uint16_t pc_port = 0;  // 0 = no PC on the WiFi side

static void say(const char *format, ...) {
  char text[LINE_SIZE];
  va_list values;
  va_start(values, format);
  vsnprintf(text, sizeof(text), format, values);
  va_end(values);
  Serial.print(text);
  if (pc_port == 0) return;
  udp.beginPacket(pc_ip, pc_port);
  udp.write((const uint8_t *)text, strlen(text));
  udp.endPacket();
}

// Why we (re)started: a brownout here means the 5 V rail sagged under servo load.
static void tell_boot() { say("B,%d\n", (int)esp_reset_reason()); }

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
  say("R,%.3f\n", median3(range_hist[0], range_hist[1], range_hist[2]));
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

// ---------------- commands ----------------
// -> false if the line is none of ours
static bool handle_line(char *line) {
  switch (line[0]) {
    case 'P': say("K,%d\n", VERSION); return true;
    case 'H': holding = true; freeze_targets(); save_pose(true); return true;
    case 'E': holding = false; attach_all(); last_cmd_ms = millis(); return true;
    case 'D': freeze_targets(); save_pose(true); detach_all(); return true;
    default: break;
  }
  if (line[0] != 'J' || line[1] != ',') return false;
  if (holding) return true;

  float q[NUM_JOINTS];
  int n = 0;
  char *save = nullptr;
  for (char *tok = strtok_r(line + 2, ",", &save); tok && n < NUM_JOINTS;
       tok = strtok_r(nullptr, ",", &save)) {
    q[n++] = atof(tok);
  }
  if (n != NUM_JOINTS) return false;  // malformed -> ignore
  for (int i = 0; i < NUM_JOINTS; ++i) target_deg[i] = rad_to_servo_deg(i, q[i]);
  const uint32_t now = millis();
  if (cmd_seen) longest_wait_ms = max(longest_wait_ms, now - last_j_ms);
  last_cmd_ms = last_j_ms = now;
  cmd_seen = true;
  wd_tripped = false;
  attach_all();
  return true;
}

static void take(Link &link, char ch) {
  if (ch == '\n' || ch == '\r') {
    link.line[link.len] = '\0';
    if (link.len > 0 && handle_line(link.line)) {
      link.last_ms = millis();
      rtc_wifi = &link == &wifi ? RTC_MAGIC : 0;
    }
    link.len = 0;
  } else if (link.len < LINE_SIZE - 1) {
    link.line[link.len++] = ch;
  } else {
    link.len = 0;  // overflow -> drop line
  }
}

static void usb_update() {
  while (Serial.available()) take(usb, (char)Serial.read());
}

// Each of these three takes up to 1 s, the servos hold still meanwhile: only while no PC is there.
static bool pi_near() {
  const int found = WiFi.scanNetworks(false, false, false, 150, WIFI_CHANNEL, PI_WIFI_NAME);
  WiFi.scanDelete();
  look_ms = millis() + PI_LOOK_MS;
  return found > 0;
}

static void net_begin(bool ok, Net which) {
  udp.stop();
  net = ok && udp.begin(WIFI_PORT) ? which : Net::OFF;
  WiFi.setTxPower(WIFI_POWER_11dBm);              // enough within a room, and the ESP32 draws less current
  if (net == Net::OFF) usb.last_ms = millis();    // try again after WIFI_AFTER_MS
}

static void join_pi() {  // goes on in the background, see wifi_update(). Our address is the same as in our own network
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // or packets wait up to 0.3 s for us
  WiFi.setAutoReconnect(true);
  const bool ok = WiFi.config(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 2), IPAddress(255, 255, 255, 0));
  if (ok) WiFi.begin(PI_WIFI_NAME, WIFI_PASSWORD, WIFI_CHANNEL);
  pi_ms = millis();
  net_begin(ok, Net::OF_PI);
}

static void open_own() {
  WiFi.setAutoReconnect(false);
  WiFi.mode(WIFI_AP);
  net_begin(WiFi.softAP(WIFI_NAME, WIFI_PASSWORD, WIFI_CHANNEL), Net::OWN);
}

static void wifi_begin() {
  WiFi.persistent(false);
  if (pi_near()) join_pi(); else open_own();
}

static void wifi_update() {
  const bool usb_quiet = millis() - usb.last_ms > WIFI_AFTER_MS;
  if (net == Net::OFF) {
    if (usb_quiet) wifi_begin();
    return;
  }
  if (net == Net::OF_PI) {
    static bool joined = false;
    if (WiFi.status() == WL_CONNECTED) {
      joined = true;
      pi_ms = millis();
    } else if (usb_quiet && millis() - pi_ms > PI_GONE_MS) {
      open_own();
      look_ms = millis() + (joined ? PI_LOOK_MS : PI_REFUSED_MS);
      joined = false;
    }
  } else if (usb_quiet && pc_port == 0 && (int32_t)(millis() - look_ms) >= 0 && pi_near()) {
    join_pi();
  }
  if (millis() - wifi.last_ms > PC_GONE_MS) pc_port = 0;
  while (udp.parsePacket() > 0) {
    char text[2 * LINE_SIZE];
    const int n = udp.read(text, sizeof(text));
    while (udp.available()) udp.read();  // too long to be ours
    if (millis() - usb.last_ms < PC_GONE_MS) continue;  // the PC at the cable goes first
    if (pc_port != 0 && (udp.remotePort() != pc_port || udp.remoteIP() != pc_ip)) continue;  // one PC at a time
    pc_ip = udp.remoteIP();
    pc_port = udp.remotePort();
    static bool told = false;
    if (!told) tell_boot();
    told = true;
    wifi.len = 0;
    for (int i = 0; i < n; ++i) take(wifi, text[i]);
  }
}

// ---------------- motion (rate limited) ----------------
// One step per servo pulse (20 ms), at even times. With the echo wait in between, the steps were up to
// 50 % too long or too short, and the arm shook while it moved. A step that was missed is made up for, or the
// arm would be slower than the PC thinks; only one, so that it does not jump after a long stall.
// -> true right after a step
static bool servo_update() {
  const uint32_t now = micros();
  int steps = 0;
  for (; (int32_t)(now - next_step_us) >= 0; next_step_us += STEP_US) ++steps;
  if (steps == 0) return false;

  if (!attached) return true;
  for (int i = 0; i < NUM_JOINTS; ++i) {
    const float vmax = i == 0 ? min(SERVOS[i].max_speed_dps, BASE_MAX_DPS) : SERVOS[i].max_speed_dps;
    const float acc = i == 0 ? BASE_ACC_DPS2 : JOINT_ACC_DPS2;
    for (int k = 0; k < 2 * min(steps, 2); ++k)
      smooth_step(target_deg[i], vmax, acc, STEP_US / 2e6f, current_deg[i], vel_dps[i]);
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
  char text[LINE_SIZE - 2] = "S";
  for (int i = 0; i < NUM_JOINTS; ++i) {
    const size_t n = strlen(text);
    snprintf(text + n, sizeof(text) - n, ",%.4f", servo_deg_to_rad(i, current_deg[i]));
  }
  say("%s\n", text);
}

// Once a second: how long did the arm have to wait for the PC?
static void wait_update() {
  static uint32_t last_ms = 0;
  const uint32_t now = millis();
  if (!cmd_seen || now - last_ms < 1000) return;
  last_ms = now;
  say("G,%lu\n", (unsigned long)max(longest_wait_ms, now - last_j_ms));
  longest_wait_ms = 0;
}

void setup() {
  Serial.begin(SERIAL_BAUD);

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
  // Power has just been switched on: open the gripper, or it would snap shut if it was closed at the end. After a
  // brownout or a crash it stays as it was, there may be an object in it.
  if (esp_reset_reason() == ESP_RST_POWERON) target_deg[GRIPPER] = current_deg[GRIPPER] = rad_to_servo_deg(GRIPPER, 0.0f);
  pulses_begin();
  for (int i = 0; i < NUM_JOINTS; ++i) {
    write_servo(i, current_deg[i]);
    set_pulses(i, true);
    delay(150);  // stagger start-up to limit inrush current on the 5 V rail
  }
  attached = true;

  pinMode(US_TRIG_PIN, OUTPUT);
  pinMode(US_ECHO_PIN, INPUT);
  digitalWrite(US_TRIG_PIN, LOW);
  tell_boot();
  // back from a brownout or a crash in the middle of a run over WiFi: the PC is waiting
  if (esp_reset_reason() != ESP_RST_POWERON && rtc_wifi == RTC_MAGIC) wifi_begin();
}

void loop() {
  usb_update();
  wifi_update();
  if (cmd_seen && !wd_tripped && millis() - last_cmd_ms > CMD_TIMEOUT_MS) {
    freeze_targets();  // PC silent: stop where we are (servos keep holding torque)
    save_pose(true);
    wd_tripped = true;
  }
  if (servo_update()) ultrasonic_update();
  state_update();
  wait_update();
  pose_save_update();
}
