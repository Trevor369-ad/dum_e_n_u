// =====================================================================
// DUM-U arm: micro-ROS client for the Waveshare "Servo Driver with ESP32"
//
//  * Subscribes  CMD_TOPIC and CMD_TOPIC_DUM_U (sensor_msgs/JointState) -> drive the servos
//  * Publishes   STATE_TOPIC (sensor_msgs/JointState)  <- servo positions
//  * Service /dum_u/set_torque (std_srvs/SetBool): torque on/off for all dum_u motors.
//    A NEW target on a command topic re-enables torque automatically.
//  * Topic /dum_u/set_zero (std_msgs/String, "all" or a joint name): current pose becomes
//    the joint zero (stored in flash, servo EEPROM untouched).
//  * Only the dum_u joints are handled; any other joint name in the
//    incoming message (e.g. dum_e) is ignored.
//  * 6 arm joints on the serial bus (ST3215 = STS protocol @1 Mbps,
//    LX-16A = 55 55 protocol @115200; edit the ARM[] table below)
//  * Gripper finger joint (prismatic, metres) -> SG90 angle -> PWM
// =====================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/string.h>
#include <std_srvs/srv/set_bool.h>
#include <Preferences.h>

#include "secrets.h"

// ---------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------
#define BUS_RX   18
#define BUS_TX   19
#define LED_PIN  2
#ifndef SG90_PIN
#define SG90_PIN 25            // pick a free header pin (not 18/19)
#endif

#define NODE_NAME    "esp32_dum_u_node"
#define CLIENT_KEY   0xAAAA0003          // must be unique per ESP on the agent
#define CMD_TOPIC    "/assembly_station_joint_commands"   // both arms (topic_based_ros2_control)
#define CMD_TOPIC_DUM_U "/dum_u_joint_commands"              // dum_u only
#define TORQUE_SERVICE  "/dum_u/set_torque"
#define ZERO_TOPIC      "/dum_u/set_zero"
#define STATE_TOPIC  "/dum_u_joint_states"

#define ENTITY_CREATE_TIMEOUT_MS 5000    // per micro-ROS entity (node, pub, sub, ...)
#define STATE_PERIOD_MS    50            // state publish rate (20 Hz)
#define CMD_MIN_PERIOD_MS  40            // max command rate handled (the 115200 LX bus is the limit)

// ST3215 motion profile (same as your leader template: WritePosEx(id,pos,800,70))
#define ST_SPEED  800                    // steps/s
#define ST_ACC    70
// LX-16A: move time is max(LX_MIN_MOVE_MS, distance / LX_MAX_DPS)
#define LX_MIN_MOVE_MS  60
#define LX_MAX_DPS      120.0f

// Gripper: finger joint travel (metres, from the URDF limits) <-> SG90 horn angle.
// The two linear limits map to the two angles; swap the angles to reverse direction.
#define GRIP_LIN_MIN_M        0.000f     // TODO: set from the URDF finger joint limits
#define GRIP_LIN_MAX_M        0.040f
#define GRIP_ANG_AT_MIN_DEG   0.0f       // SG90 angle when finger is at GRIP_LIN_MIN_M
#define GRIP_ANG_AT_MAX_DEG   90.0f      // SG90 angle when finger is at GRIP_LIN_MAX_M
#define SG90_MIN_US  500                 // pulse for 0 deg
#define SG90_MAX_US  2400                // pulse for 180 deg
#define SG90_CH      0                   // LEDC channel

#define NAME_BUF 48                      // joint names here are up to 37 chars

// ---------------------------------------------------------------------
// Joint table (names from the assembly_station xacro, dum_u only)
// dir/offset: servoAngle(deg, relative to servo centre) = dir * jointDeg + offsetDeg
// Servo centre: ST3215 raw 2048 (0..360 deg), LX-16A raw 500 (0..240 deg).
// ---------------------------------------------------------------------
enum ServoType : uint8_t { ST3215, LX16A };
struct Joint { const char *name; uint8_t id; ServoType type; float dir; float offsetDeg; };

static const Joint ARM[] = {
  { "dum_u_DUM-U_link1_DUM-U_link2_joint", 0, ST3215, 1.0f, 0.0f },
  { "dum_u_DUM-U_link2_DUM-U_link3_joint", 1, LX16A,  1.0f, 0.0f },
  { "dum_u_DUM-U_link3_DUM-U_link4_joint", 2, LX16A,  1.0f, 0.0f },
  { "dum_u_DUM-U_link4_DUM-U_link5_joint", 3, LX16A,  1.0f, 0.0f },
  { "dum_u_DUM-U_link5_DUM-U_link6_joint", 4, LX16A,  1.0f, 0.0f },
  { "dum_u_DUM-U_link6_DUM-U_link7_joint", 5, LX16A,  1.0f, 0.0f },
};
static const size_t NUM_ARM = sizeof(ARM) / sizeof(ARM[0]);
static const char *GRIPPER_JOINT = "dum_u_DUM-U_link7_DUM-U_finger1_joint";
static const size_t NUM_JOINTS = NUM_ARM + 1;      // arm + gripper
#define CMD_MAX_JOINTS 16                           // incoming message may hold both arms (14)

struct JointRT { int lastRaw = -1; uint8_t fails = 0; uint32_t retryAt = 0; bool torqueOn = false; };
static JointRT rt[NUM_ARM];

// Joint zero = servo raw value that corresponds to joint angle 0 (persisted in flash).
// Default is the servo centre; changed with the set_zero topic.
static int    zeroRaw[NUM_ARM];
static double lastCmdRad[NUM_ARM];
static bool   hasCmd[NUM_ARM];
static Preferences prefs;

static int centreRaw(size_t k) { return ARM[k].type == ST3215 ? 2048 : 500; }
static void loadZeros() {
  prefs.begin("dum_u", true);
  for (size_t k = 0; k < NUM_ARM; k++) { char key[8]; snprintf(key, sizeof(key), "z%u", (unsigned)k); zeroRaw[k] = prefs.getInt(key, centreRaw(k)); }
  prefs.end();
}
static void saveZero(size_t k) {
  char key[8]; snprintf(key, sizeof(key), "z%u", (unsigned)k);
  prefs.begin("dum_u", false); prefs.putInt(key, zeroRaw[k]); prefs.end();
}

// ---------------------------------------------------------------------
// Serial bus: baud switching + packet helpers (ST3215 @1M, LX-16A @115200)
// ---------------------------------------------------------------------
HardwareSerial &bus = Serial1;
static const uint32_t LX_BAUD = 115200;
static const uint32_t ST_BAUD = 1000000;
static uint32_t curBaud = 0;
#define STATUS_TIMEOUT_MS 15

static void useBaud(uint32_t b) {
  if (b == curBaud) return;
  bus.flush();
  bus.updateBaudRate(b);
  curBaud = b;
  delay(2);
}

static uint8_t lastSent[24]; static uint8_t lastSentLen = 0;
static void sendRaw(const uint8_t *buf, uint8_t n) {
  while (bus.available()) bus.read();
  bus.write(buf, n);
  bus.flush();
  memcpy(lastSent, buf, n); lastSentLen = n;
}

// Reads one packet with a 2-byte header; skips the echo of our own packet.
static int readPacket(uint8_t hdr, uint8_t *pkt, uint8_t maxLen, uint32_t timeoutMs) {
  uint8_t n = 0; uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (!bus.available()) continue;
    uint8_t b = bus.read();
    if (n < 2) { n = (b == hdr) ? n + 1 : 0; pkt[0] = pkt[1] = hdr; continue; }
    pkt[n++] = b;
    if (n == 4 && (pkt[3] < 2 || pkt[3] + 4 > maxLen)) { n = 0; continue; }
    if (n >= 4 && n == pkt[3] + 4 - (hdr == 0x55 ? 1 : 0)) {
      if (n == lastSentLen && memcmp(pkt, lastSent, n) == 0) { n = 0; continue; }  // echo
      return n;
    }
  }
  return -1;
}

static uint8_t sumNot(const uint8_t *p, uint8_t n) { uint16_t s = 0; for (uint8_t i = 0; i < n; i++) s += p[i]; return (uint8_t)~s; }

// ---- LX-16A: 55 55 | ID | LEN | CMD | params | CHK  (LEN = params + 3)
static const uint8_t LX_MOVE_TIME_WRITE = 1, LX_POS_READ = 28, LX_MOTOR_MODE = 29, LX_LOAD = 31;

static void lxSend(uint8_t id, uint8_t cmd, const uint8_t *p, uint8_t np) {
  useBaud(LX_BAUD);
  uint8_t b[16] = { 0x55, 0x55, id, (uint8_t)(np + 3), cmd };
  for (uint8_t i = 0; i < np; i++) b[5 + i] = p[i];
  b[5 + np] = sumNot(&b[2], 3 + np);
  sendRaw(b, 6 + np);
}

static int lxRead(uint8_t id, uint8_t cmd, uint8_t *out, uint8_t maxOut) {
  lxSend(id, cmd, nullptr, 0);
  uint8_t pkt[16];
  uint32_t t0 = millis();
  while (millis() - t0 < STATUS_TIMEOUT_MS) {
    int n = readPacket(0x55, pkt, sizeof(pkt), STATUS_TIMEOUT_MS);
    if (n < 0) return -1;
    uint8_t np = pkt[3] - 3;
    if (pkt[n - 1] != sumNot(&pkt[2], 3 + np)) continue;
    if (pkt[4] != cmd || np == 0 || pkt[2] != id) continue;
    for (uint8_t i = 0; i < np && i < maxOut; i++) out[i] = pkt[5 + i];
    return np;
  }
  return -1;
}

// ---- ST3215 (STS): FF FF | ID | LEN | INST | params | CHK  (LEN = params + 2)
static const uint8_t ST_READ = 0x02, ST_WRITE = 0x03;
static const uint8_t ST_REG_MODE = 33, ST_REG_TORQUE_EN = 40, ST_REG_ACC = 41, ST_REG_POS = 56;

static void stSend(uint8_t id, uint8_t inst, const uint8_t *p, uint8_t np) {
  useBaud(ST_BAUD);
  uint8_t b[24] = { 0xFF, 0xFF, id, (uint8_t)(np + 2), inst };
  for (uint8_t i = 0; i < np; i++) b[5 + i] = p[i];
  b[5 + np] = sumNot(&b[2], 3 + np);
  sendRaw(b, 6 + np);
}

static void stWrite(uint8_t id, uint8_t reg, const uint8_t *data, uint8_t n) {
  uint8_t p[16]; p[0] = reg;
  for (uint8_t i = 0; i < n; i++) p[1 + i] = data[i];
  stSend(id, ST_WRITE, p, n + 1);
  uint8_t pkt[16]; readPacket(0xFF, pkt, sizeof(pkt), 10);   // swallow status reply
}
static void stWrite1(uint8_t id, uint8_t reg, uint8_t v) { stWrite(id, reg, &v, 1); }

static bool stRead(uint8_t id, uint8_t reg, uint8_t n, uint8_t *out) {
  uint8_t p[2] = { reg, n };
  stSend(id, ST_READ, p, 2);
  uint8_t pkt[24];
  int len = readPacket(0xFF, pkt, sizeof(pkt), STATUS_TIMEOUT_MS);
  if (len < 0 || pkt[3] != n + 2) return false;
  if (pkt[len - 1] != sumNot(&pkt[2], len - 3)) return false;
  if (pkt[2] != id) return false;
  for (uint8_t i = 0; i < n; i++) out[i] = pkt[5 + i];
  return true;
}

static int16_t stSigned(uint16_t v, uint8_t signBit) { return (v & (1u << signBit)) ? -(int16_t)(v & ((1u << signBit) - 1)) : (int16_t)v; }

// ---------------------------------------------------------------------
// Joint <-> raw servo conversions
// ---------------------------------------------------------------------
static const float ST_DEG_PER_STEP = 360.0f / 4096.0f;
static const float LX_DEG_PER_STEP = 0.24f;

static int jointToRaw(size_t k, double rad) {
  const Joint &j = ARM[k];
  float servoDeg = j.dir * (float)(rad * 180.0 / PI) + j.offsetDeg;          // relative to the joint zero
  float step = (j.type == ST3215) ? ST_DEG_PER_STEP : LX_DEG_PER_STEP;
  int maxRaw = (j.type == ST3215) ? 4095 : 1000;
  return constrain((int)lroundf(zeroRaw[k] + servoDeg / step), 0, maxRaw);
}

static double rawToJoint(size_t k, int raw) {
  const Joint &j = ARM[k];
  float step = (j.type == ST3215) ? ST_DEG_PER_STEP : LX_DEG_PER_STEP;
  float servoDeg = (raw - zeroRaw[k]) * step;
  return (double)((servoDeg - j.offsetDeg) * j.dir) * PI / 180.0;            // dir is +/-1
}

// ---------------------------------------------------------------------
// Per-joint servo operations
// ---------------------------------------------------------------------
static bool ready(size_t k) { return millis() >= rt[k].retryAt; }
static void noteResult(size_t k, bool ok) {
  if (ok) { rt[k].fails = 0; return; }
  if (++rt[k].fails >= 3) { rt[k].retryAt = millis() + 2000; rt[k].fails = 0; }  // back off a dead servo
}

static bool readRaw(const Joint &j, int &raw) {
  if (j.type == ST3215) {
    uint8_t d[2]; if (!stRead(j.id, ST_REG_POS, 2, d)) return false;
    raw = stSigned(d[0] | (d[1] << 8), 15); return true;
  }
  uint8_t r[2]; if (lxRead(j.id, LX_POS_READ, r, 2) != 2) return false;
  raw = (int16_t)(r[0] | (r[1] << 8)); return true;
}

static void moveRaw(size_t k, int raw) {
  const Joint &j = ARM[k];
  if (j.type == ST3215) {
    uint16_t spd = ST_SPEED;
    uint8_t d[7] = { ST_ACC, (uint8_t)(raw & 0xFF), (uint8_t)(raw >> 8), 0, 0,
                     (uint8_t)(spd & 0xFF), (uint8_t)(spd >> 8) };
    stWrite(j.id, ST_REG_ACC, d, 7);                    // acc, goal pos, time(0), speed
  } else {
    int delta = (rt[k].lastRaw < 0) ? 0 : abs(raw - rt[k].lastRaw);
    uint32_t tSpeed = (uint32_t)(delta * LX_DEG_PER_STEP / LX_MAX_DPS * 1000.0f);
    uint32_t t = tSpeed > LX_MIN_MOVE_MS ? tSpeed : LX_MIN_MOVE_MS;
    if (t > 30000) t = 30000;
    uint8_t p[4] = { (uint8_t)(raw & 0xFF), (uint8_t)(raw >> 8), (uint8_t)(t & 0xFF), (uint8_t)(t >> 8) };
    lxSend(j.id, LX_MOVE_TIME_WRITE, p, 4);
  }
  rt[k].lastRaw = raw;
}

static void setPositionMode(const Joint &j) {
  if (j.type == ST3215) { stWrite1(j.id, ST_REG_MODE, 0); return; }
  uint8_t p[4] = { 0, 0, 0, 0 }; lxSend(j.id, LX_MOTOR_MODE, p, 4);
}
static void setTorque(const Joint &j, bool on) {
  if (j.type == ST3215) { stWrite1(j.id, ST_REG_TORQUE_EN, on ? 1 : 0); return; }
  uint8_t p[1] = { (uint8_t)(on ? 1 : 0) }; lxSend(j.id, LX_LOAD, p, 1);
}

// Hold the current pose, then enable torque (avoids a jump to a stale goal).
static void enableTorque(size_t k) {
  int raw;
  if (readRaw(ARM[k], raw)) { setPositionMode(ARM[k]); rt[k].lastRaw = raw; moveRaw(k, raw); }  // goal = current pose
  setTorque(ARM[k], true);
  rt[k].torqueOn = true;
}
static void disableTorque(size_t k) { setTorque(ARM[k], false); rt[k].torqueOn = false; }

// Hold the current pose, then enable torque (avoids a jump to a stale goal).
static void initServos() {
  for (size_t k = 0; k < NUM_ARM; k++) {
    int raw = -1; bool ok = false;
    for (int tries = 0; tries < 3 && !ok; tries++) ok = readRaw(ARM[k], raw);
    if (!ok) { Serial.printf("[servo] %s (ID %d): no reply\n", ARM[k].name, ARM[k].id); continue; }
    setPositionMode(ARM[k]);
    rt[k].lastRaw = raw;
    moveRaw(k, raw);
    setTorque(ARM[k], true);
    rt[k].torqueOn = true;
    Serial.printf("[servo] %s (ID %d, %s): raw %d\n", ARM[k].name, ARM[k].id,
                  ARM[k].type == ST3215 ? "ST3215" : "LX-16A", raw);
  }
}

// ---------------------------------------------------------------------
// Gripper: finger translation (m) -> SG90 angle (deg) -> PWM pulse
// ---------------------------------------------------------------------
static bool  gripperAttached = false;
static float gripperLin = GRIP_LIN_MIN_M;     // last commanded finger position (no feedback on an SG90)
static float gripperLastAngle = -1000.0f;

static float gripperLinearToAngle(float x) {
  float xc = constrain(x, GRIP_LIN_MIN_M, GRIP_LIN_MAX_M);
  float t = (xc - GRIP_LIN_MIN_M) / (GRIP_LIN_MAX_M - GRIP_LIN_MIN_M);   // 0..1
  return GRIP_ANG_AT_MIN_DEG + t * (GRIP_ANG_AT_MAX_DEG - GRIP_ANG_AT_MIN_DEG);
}

static void sg90WriteAngle(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  uint32_t us = SG90_MIN_US + (uint32_t)(deg / 180.0f * (SG90_MAX_US - SG90_MIN_US));
  uint32_t duty = us * 65535UL / 20000UL;                                // 16-bit duty at 50 Hz
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SG90_PIN, duty);
#else
  ledcWrite(SG90_CH, duty);
#endif
}

static void gripperAttach() {
  if (gripperAttached) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SG90_PIN, 50, 16);
#else
  ledcSetup(SG90_CH, 50, 16);
  ledcAttachPin(SG90_PIN, SG90_CH);
#endif
  gripperAttached = true;
}

static void gripperCommand(double lin) {
  gripperLin = constrain((float)lin, GRIP_LIN_MIN_M, GRIP_LIN_MAX_M);
  float angle = gripperLinearToAngle(gripperLin);
  if (fabsf(angle - gripperLastAngle) < 0.5f) return;                     // ignore jitter
  gripperAttach();                                                        // PWM (re)starts on a new command
  sg90WriteAngle(angle);
  gripperLastAngle = angle;
}

// "Torque off" for the SG90 = stop the PWM (pin held low, no holding torque).
static void gripperRelease() {
  if (!gripperAttached) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(SG90_PIN);
#else
  ledcDetachPin(SG90_PIN);
#endif
  pinMode(SG90_PIN, OUTPUT); digitalWrite(SG90_PIN, LOW);
  gripperAttached = false;
}
// "Torque on": resume PWM at the last commanded angle (if there was one).
static void gripperHold() {
  if (gripperLastAngle < -500.0f) return;
  gripperAttach();
  sg90WriteAngle(gripperLastAngle);
}

// ---------------------------------------------------------------------
// micro-ROS
// ---------------------------------------------------------------------
static char ssid[] = WIFI_SSID;
static char pass[] = WIFI_PASS;
static char agentIp[] = AGENT_IP;

static rcl_subscription_t subscriber;
static rcl_subscription_t subscriber_dum_u;
static rcl_publisher_t publisher;
static sensor_msgs__msg__JointState command_msg;
static sensor_msgs__msg__JointState command_msg_dum_u;
static sensor_msgs__msg__JointState state_msg;
static rclc_executor_t executor;
static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rcl_timer_t timer;

// Entity creation failures are reported and retried (no reboot).
#define CHECK(fn) { rcl_ret_t rc_ = (fn); if (rc_ != RCL_RET_OK) { \
    Serial.printf("[ERROR] line %d rc=%d%s%s\n", __LINE__, (int)rc_, rcl_error_is_set() ? ": " : "", \
                  rcl_error_is_set() ? rcl_get_error_string().str : ""); \
    rcl_reset_error(); return false; } }
#define RCSOFTCHECK(fn) { rcl_ret_t rc_ = (fn); (void)rc_; }

static void allocStrSeq(rosidl_runtime_c__String__Sequence &seq, size_t n) {
  seq.data = (rosidl_runtime_c__String *)calloc(n, sizeof(rosidl_runtime_c__String));
  for (size_t i = 0; i < n; i++) {
    seq.data[i].data = (char *)calloc(NAME_BUF, 1);
    seq.data[i].capacity = NAME_BUF;
    seq.data[i].size = 0;
  }
  seq.size = 0; seq.capacity = n;
}
static void allocDoubleSeq(rosidl_runtime_c__double__Sequence &seq, size_t n) {
  seq.data = (double *)calloc(n, sizeof(double));
  seq.size = 0; seq.capacity = n;
}

// Preallocated receive buffer (names are up to 37 chars, a message may carry 14+ joints)
static void initCommandMsg(sensor_msgs__msg__JointState &m) {
  memset(&m, 0, sizeof(m));
  allocStrSeq(m.name, CMD_MAX_JOINTS);
  allocDoubleSeq(m.position, CMD_MAX_JOINTS);
  allocDoubleSeq(m.velocity, CMD_MAX_JOINTS);
  allocDoubleSeq(m.effort, CMD_MAX_JOINTS);
  m.header.frame_id.data = (char *)calloc(NAME_BUF, 1);
  m.header.frame_id.capacity = NAME_BUF;
}

// commands -> servos
static void handleCommand(const sensor_msgs__msg__JointState *msg, uint32_t &lastMs) {
  uint32_t now = millis();
  if (now - lastMs < CMD_MIN_PERIOD_MS) return;
  lastMs = now;

  size_t n = msg->name.size < msg->position.size ? msg->name.size : msg->position.size;
  double target[NUM_ARM]; bool have[NUM_ARM] = { false };

  for (size_t i = 0; i < n; i++) {
    const char *nm = msg->name.data[i].data;
    double pos = msg->position.data[i];
    if (strcmp(nm, GRIPPER_JOINT) == 0) { gripperCommand(pos); continue; }
    for (size_t k = 0; k < NUM_ARM; k++)
      if (strcmp(nm, ARM[k].name) == 0) { target[k] = pos; have[k] = true; break; }
  }
  // table order = ST3215 first, then LX-16A: fewest baud switches
  for (size_t k = 0; k < NUM_ARM; k++) {
    if (!have[k]) continue;
    lastCmdRad[k] = target[k]; hasCmd[k] = true;
    if (!ready(k)) continue;
    int raw = jointToRaw(k, target[k]);
    if (!rt[k].torqueOn) {
      // torque is off: a repeated hold command keeps it off, a NEW target switches it back on
      int dead = (ARM[k].type == ST3215) ? 4 : 2;
      if (rt[k].lastRaw >= 0 && abs(raw - rt[k].lastRaw) <= dead) continue;
      enableTorque(k);
    }
    if (raw != rt[k].lastRaw) moveRaw(k, raw);
  }
}

static uint32_t lastCmdMs = 0, lastCmdDumUMs = 0;   // separate rate limit per topic
static void command_callback(const void *msgin) {
  handleCommand((const sensor_msgs__msg__JointState *)msgin, lastCmdMs);
}
static void command_dum_u_callback(const void *msgin) {
  handleCommand((const sensor_msgs__msg__JointState *)msgin, lastCmdDumUMs);
}

// servos -> ROS
static void timer_callback(rcl_timer_t *t, int64_t last_call_time) {
  RCLC_UNUSED(last_call_time);
  if (t == NULL) return;
  for (size_t k = 0; k < NUM_ARM; k++) {
    if (!ready(k)) continue;
    int raw;
    bool ok = readRaw(ARM[k], raw);
    noteResult(k, ok);
    if (ok) state_msg.position.data[k] = rawToJoint(k, raw);
  }
  state_msg.position.data[NUM_ARM] = gripperLin;     // open loop: last commanded finger position
  RCSOFTCHECK(rcl_publish(&publisher, &state_msg, NULL));
}

// ---- torque service -------------------------------------------------
static rcl_service_t torque_service;
static std_srvs__srv__SetBool_Request  torque_req;
static std_srvs__srv__SetBool_Response torque_res;

static void setResponseText(const char *txt) {
  strncpy(torque_res.message.data, txt, torque_res.message.capacity - 1);
  torque_res.message.data[torque_res.message.capacity - 1] = 0;
  torque_res.message.size = strlen(torque_res.message.data);
}

static void torque_service_callback(const void *req, void *res) {
  const std_srvs__srv__SetBool_Request *rq = (const std_srvs__srv__SetBool_Request *)req;
  std_srvs__srv__SetBool_Response *rs = (std_srvs__srv__SetBool_Response *)res;
  if (rq->data) {
    for (size_t k = 0; k < NUM_ARM; k++) enableTorque(k);     // hold the pose the arm is in now
    gripperHold();
    setResponseText("torque enabled");
  } else {
    for (size_t k = 0; k < NUM_ARM; k++) disableTorque(k);
    gripperRelease();
    setResponseText("torque disabled");
  }
  rs->success = true;
  rs->message = torque_res.message;
}

// ---- zero calibration topic -------------------------------------------
static rcl_subscription_t subscriber_zero;
static std_msgs__msg__String zero_msg;

static void zero_callback(const void *msgin) {
  const std_msgs__msg__String *m = (const std_msgs__msg__String *)msgin;
  const char *who = m->data.data;
  bool all = (m->data.size == 0) || strcmp(who, "all") == 0;
  int done = 0;
  for (size_t k = 0; k < NUM_ARM; k++) {
    if (!all && strcmp(who, ARM[k].name) != 0) continue;
    int raw;
    if (!readRaw(ARM[k], raw)) { Serial.printf("[zero] %s: no reply\n", ARM[k].name); continue; }
    zeroRaw[k] = raw;
    saveZero(k);
    // keep "no motion" semantics: re-map the last commanded angle so a repeated hold command is a no-op
    if (hasCmd[k]) rt[k].lastRaw = jointToRaw(k, lastCmdRad[k]);
    Serial.printf("[zero] %s: raw %d is now 0 rad\n", ARM[k].name, raw);
    done++;
  }
  if (!done) Serial.printf("[zero] no joint matched '%s'\n", who);
}

static bool supportUp = false, executorUp = false;

static bool create_entities() {
  allocator = rcl_get_default_allocator();
  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  CHECK(rcl_init_options_init(&init_options, allocator));
  rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
  CHECK(rmw_uros_options_set_client_key(CLIENT_KEY, rmw_options));
  CHECK(rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator));
  supportUp = true;

  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  // give the agent time to create each entity (default is 1 s; the first Fast DDS participant can be slow)
  (void)rmw_uros_set_context_entity_creation_session_timeout(rmw_context, ENTITY_CREATE_TIMEOUT_MS);
  // don't block on teardown when the agent is gone
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  CHECK(rclc_node_init_default(&node, NODE_NAME, "", &support));
  CHECK(rclc_subscription_init_default(&subscriber, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), CMD_TOPIC));
  CHECK(rclc_subscription_init_default(&subscriber_dum_u, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), CMD_TOPIC_DUM_U));
  CHECK(rclc_subscription_init_default(&subscriber_zero, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), ZERO_TOPIC));
  CHECK(rclc_service_init_default(&torque_service, &node,
          ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, SetBool), TORQUE_SERVICE));
  CHECK(rclc_publisher_init_default(&publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), STATE_TOPIC));
  CHECK(rclc_timer_init_default2(&timer, &support, RCL_MS_TO_NS(STATE_PERIOD_MS), timer_callback, true));

  CHECK(rclc_executor_init(&executor, &support.context, 5, &allocator));
  executorUp = true;
  CHECK(rclc_executor_add_subscription(&executor, &subscriber, &command_msg, &command_callback, ON_NEW_DATA));
  CHECK(rclc_executor_add_subscription(&executor, &subscriber_dum_u, &command_msg_dum_u, &command_dum_u_callback, ON_NEW_DATA));
  CHECK(rclc_executor_add_subscription(&executor, &subscriber_zero, &zero_msg, &zero_callback, ON_NEW_DATA));
  CHECK(rclc_executor_add_service(&executor, &torque_service, &torque_req, &torque_res, torque_service_callback));
  CHECK(rclc_executor_add_timer(&executor, &timer));
  return true;
}

static void destroy_entities() {
  if (!supportUp) return;
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  if (executorUp) { rclc_executor_fini(&executor); executorUp = false; }
  rcl_subscription_fini(&subscriber, &node);
  rcl_subscription_fini(&subscriber_dum_u, &node);
  rcl_subscription_fini(&subscriber_zero, &node);
  rcl_service_fini(&torque_service, &node);
  rcl_publisher_fini(&publisher, &node);
  rcl_timer_fini(&timer);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
  rcl_reset_error();
  supportUp = false;
}

enum AgentState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
static AgentState agentState = WAITING_AGENT;

void setup() {
  Serial.begin(115200);
  Serial.println("DUM-U micro-ROS node starting");
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  bus.begin(ST_BAUD, SERIAL_8N1, BUS_RX, BUS_TX);
  curBaud = ST_BAUD;

  // ---- message memory (names are up to 37 chars, incoming msg may carry 14+ joints)
  initCommandMsg(command_msg);
  initCommandMsg(command_msg_dum_u);
  zero_msg.data.data = (char *)calloc(NAME_BUF, 1);
  zero_msg.data.capacity = NAME_BUF; zero_msg.data.size = 0;
  memset(&torque_req, 0, sizeof(torque_req));
  memset(&torque_res, 0, sizeof(torque_res));
  torque_res.message.data = (char *)calloc(48, 1);
  torque_res.message.capacity = 48;

  memset(&state_msg, 0, sizeof(state_msg));
  allocStrSeq(state_msg.name, NUM_JOINTS);
  allocDoubleSeq(state_msg.position, NUM_JOINTS);
  state_msg.header.frame_id.data = (char *)calloc(1, 1);
  state_msg.header.frame_id.capacity = 1;
  for (size_t k = 0; k < NUM_ARM; k++) {
    strncpy(state_msg.name.data[k].data, ARM[k].name, NAME_BUF - 1);
    state_msg.name.data[k].size = strlen(ARM[k].name);
  }
  strncpy(state_msg.name.data[NUM_ARM].data, GRIPPER_JOINT, NAME_BUF - 1);
  state_msg.name.data[NUM_ARM].size = strlen(GRIPPER_JOINT);
  state_msg.name.size = NUM_JOINTS;
  state_msg.position.size = NUM_JOINTS;

  loadZeros();
  initServos();

  // ---- transport (blocks until Wi-Fi is up); the agent connection is handled in loop()
  set_microros_wifi_transports(ssid, pass, agentIp, AGENT_PORT);
  Serial.println("Wi-Fi up, waiting for micro-ROS agent...");
}

void loop() {
  static uint32_t lastCheck = 0, retryAt = 0;
  switch (agentState) {
    case WAITING_AGENT:
      if (millis() >= retryAt && millis() - lastCheck > 500) {
        lastCheck = millis();
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) agentState = AGENT_AVAILABLE;
      }
      break;

    case AGENT_AVAILABLE:
      Serial.println("Agent found, creating entities...");
      if (create_entities()) {
        agentState = AGENT_CONNECTED;
        digitalWrite(LED_PIN, HIGH);
        Serial.println("micro-ROS node running");
      } else {
        destroy_entities();                 // clean up and retry (the arm keeps holding its pose)
        agentState = WAITING_AGENT;
        retryAt = millis() + 2000;
      }
      break;

    case AGENT_CONNECTED:
      if (millis() - lastCheck > 1000) {
        lastCheck = millis();
        if (rmw_uros_ping_agent(100, 3) != RMW_RET_OK) { agentState = AGENT_DISCONNECTED; break; }
      }
      RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
      break;

    case AGENT_DISCONNECTED:
      Serial.println("Agent lost, reconnecting...");
      digitalWrite(LED_PIN, LOW);
      destroy_entities();
      agentState = WAITING_AGENT;
      retryAt = millis() + 1000;
      break;
  }
}