#include <Arduino.h>
#include <WiFi.h>
#include <stdio.h>
#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <sensor_msgs/msg/joint_state.h>
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>

// Set to 0 for stock precompiled micro_ros_arduino (RMW_UXRCE_MAX_SERVICES=1).
// Set to 1 ONLY if you rebuilt micro_ros_arduino with RMW_UXRCE_MAX_SERVICES >= 8.
#define USE_PER_MOTOR_SERVICES 0

#if USE_PER_MOTOR_SERVICES
  #include <std_srvs/srv/set_bool.h>
#else
  #include <example_interfaces/srv/add_two_ints.h>
#endif

// ---------------- Wi-Fi & micro-ROS Agent Configuration ----------------
// Must be 2.4 GHz Wi-Fi (ESP32 does not support 5 GHz).
// Declared as char[] because micro_ros_arduino takes non-const char*.
char WIFI_SSID[] = "dum_u";
char WIFI_PASS[] = "dum_u123";
char AGENT_IP[]  = "10.97.140.176"; // IP of the PC/Pi running micro_ros_agent
static constexpr uint16_t AGENT_PORT = 8888;

// ---------------- ROS 2 Topic & Service Configuration ----------------
#define JOINT_STATES_TOPIC   "/dum_u_joint_states"
#define JOINT_COMMANDS_TOPIC "/dum_u_joint_commands"
#define TORQUE_SERVICE_NAME  "/dum_u_set_torque"
#define NODE_NAME            "dum_u_servo_controller"

// ---------------- Waveshare ESP32 Servo Bus (Serial1) ----------------
static constexpr int SERVO_RX_PIN = 18; // S_RXD
static constexpr int SERVO_TX_PIN = 19; // S_TXD
static constexpr uint32_t BAUD_LX16A   = 115200;
static constexpr uint32_t BAUD_STS_ALT = 1000000;
static constexpr uint8_t  STS_ID       = 0;

uint32_t currentBusBaud  = 0;
uint32_t stsDetectedBaud = BAUD_LX16A;

// ---------------- Joint Mapping from Xacro (dum-u only) ----------------
struct JointConfig {
  const char *name;
  uint8_t servo_id;
  float direction;           // +1.0f or -1.0f
  float zero_deg_in_motor;   // Motor deg corresponding to URDF 0.0 rad
  float default_speed_deg_s; // Used when JointState.velocity is empty or 0
};

static constexpr size_t NUM_JOINTS = 7;
static constexpr size_t CMD_MAX_JOINTS = 16;

// JointConfig DUM_U_JOINTS[NUM_JOINTS] = {
//   { "dum_u_DUM-U_link1_DUM-U_link2_joint",   0, 1.0f,   0.0f, 90.0f }, // STS3215 (ID 0)
//   { "dum_u_DUM-U_link2_DUM-U_link3_joint",   1, 1.0f, 120.0f, 90.0f }, // LX-16A  (ID 1)
//   { "dum_u_DUM-U_link3_DUM-U_link4_joint",   2, 1.0f, 120.0f, 90.0f }, // LX-16A  (ID 2)
//   { "dum_u_DUM-U_link4_DUM-U_link5_joint",   3, 1.0f, 120.0f, 90.0f }, // LX-16A  (ID 3)
//   { "dum_u_DUM-U_link5_DUM-U_link6_joint",   4, 1.0f, 120.0f, 90.0f }, // LX-16A  (ID 4)
//   { "dum_u_DUM-U_link6_DUM-U_link7_joint",   5, 1.0f, 120.0f, 90.0f }, // LX-16A  (ID 5)
//   { "dum_u_DUM-U_link7_DUM-U_finger1_joint", 6, 1.0f,   0.0f, 90.0f }, // LX-16A  (ID 6)
// };

JointConfig DUM_U_JOINTS[NUM_JOINTS] = {
  { "dum_u_DUM-U_link1_DUM-U_link2_joint",   0, 1.0f, 0.0f, 90.0f }, // STS3215 (ID 0)
  { "dum_u_DUM-U_link2_DUM-U_link3_joint",   1, 1.0f, 0.0f, 90.0f }, // LX-16A  (ID 1)
  { "dum_u_DUM-U_link3_DUM-U_link4_joint",   2, 1.0f, 0.0f, 90.0f }, // LX-16A  (ID 2)
  { "dum_u_DUM-U_link4_DUM-U_link5_joint",   3, 1.0f, 0.0f, 90.0f }, // LX-16A  (ID 3)
  { "dum_u_DUM-U_link5_DUM-U_link6_joint",   4, 1.0f, 0.0f, 90.0f }, // LX-16A  (ID 4)
  { "dum_u_DUM-U_link6_DUM-U_link7_joint",   5, 1.0f, 0.0f, 90.0f }, // LX-16A  (ID 5)
  { "dum_u_DUM-U_link7_DUM-U_finger1_joint", 6, 1.0f, 0.0f, 90.0f }, // LX-16A  (ID 6)
};

float lastMotorDeg[NUM_JOINTS]  = {0.0f};
bool  motorValid[NUM_JOINTS]    = {false};
bool  torqueEnabled[NUM_JOINTS] = {false};
uint32_t lastPollMs = 0;

// ---------------- Protocol Constants ----------------
static constexpr uint8_t LX_HEADER = 0x55;
static constexpr uint8_t LX_CMD_MOVE_TIME_WRITE      = 0x01;
static constexpr uint8_t LX_CMD_POS_READ             = 0x1C;
static constexpr uint8_t LX_CMD_LOAD_OR_UNLOAD_WRITE = 0x1F;

static constexpr uint8_t STS_HEADER = 0xFF;
static constexpr uint8_t STS_INST_READ  = 0x02;
static constexpr uint8_t STS_INST_WRITE = 0x03;
static constexpr uint8_t STS_REG_TORQUE_ENABLE = 40;
static constexpr uint8_t STS_REG_GOAL_POS      = 42;
static constexpr uint8_t STS_REG_PRESENT_POS   = 56;

// ============================================================================
//                          LOW-LEVEL SERVO DRIVERS
// ============================================================================

void ensureBusBaud(uint32_t baud) {
  if (currentBusBaud != baud) {
    Serial1.flush();
    Serial1.updateBaudRate(baud);
    delayMicroseconds(200);
    while (Serial1.available()) Serial1.read();
    currentBusBaud = baud;
  }
}

uint8_t lxChecksum(const uint8_t *buf, uint8_t lenField) {
  uint16_t sum = 0;
  for (uint8_t i = 2; i < 2 + lenField; i++) sum += buf[i];
  return (uint8_t)(~sum);
}

void lxSend(uint8_t id, uint8_t cmd, const uint8_t *params, uint8_t paramLen) {
  ensureBusBaud(BAUD_LX16A);
  uint8_t pkt[16];
  uint8_t lenField = 3 + paramLen;
  pkt[0] = LX_HEADER; pkt[1] = LX_HEADER;
  pkt[2] = id;        pkt[3] = lenField; pkt[4] = cmd;
  for (uint8_t i = 0; i < paramLen; i++) pkt[5 + i] = params[i];
  pkt[5 + paramLen] = lxChecksum(pkt, lenField);

  while (Serial1.available()) Serial1.read();
  Serial1.write(pkt, 6 + paramLen);
  Serial1.flush();
}

bool lxReadResponse(uint8_t expectedId, uint8_t expectedCmd, uint8_t *outParams, uint8_t &outParamLen, uint32_t timeoutMs = 10) {
  uint32_t start = millis();
  uint8_t state = 0, buf[16], lenField = 0, idx = 0;
  while (millis() - start < timeoutMs) {
    if (!Serial1.available()) { delayMicroseconds(50); continue; }
    uint8_t b = Serial1.read();
    switch (state) {
      case 0: if (b == LX_HEADER) { buf[0] = b; state = 1; } break;
      case 1: if (b == LX_HEADER) { buf[1] = b; state = 2; } else state = 0; break;
      case 2: buf[2] = b; state = 3; break;
      case 3:
        lenField = b;
        if (lenField < 3 || lenField > 12) { state = 0; break; }
        buf[3] = b; idx = 4; state = 4;
        break;
      case 4:
        buf[idx++] = b;
        if (idx == 3 + lenField) {
          if (buf[idx - 1] == lxChecksum(buf, lenField) && buf[2] == expectedId && buf[4] == expectedCmd) {
            outParamLen = lenField - 3;
            for (uint8_t i = 0; i < outParamLen; i++) outParams[i] = buf[5 + i];
            return true;
          }
          state = 0;
        }
        break;
    }
  }
  return false;
}

bool lxReadAngleDeg(uint8_t id, float &angleDeg) {
  lxSend(id, LX_CMD_POS_READ, nullptr, 0);
  uint8_t params[4], pLen = 0;
  if (!lxReadResponse(id, LX_CMD_POS_READ, params, pLen) || pLen < 2) return false;
  int16_t raw = (int16_t)((uint16_t)params[0] | ((uint16_t)params[1] << 8));
  angleDeg = raw * 0.24f;
  return true;
}

void lxMoveWithCachedCurrent(uint8_t id, float targetDeg, float speedDegPerSec, float cachedCurDeg) {
  targetDeg = constrain(targetDeg, 0.0f, 240.0f);
  if (speedDegPerSec < 1.0f) speedDegPerSec = 90.0f;

  uint32_t timeMs = (uint32_t)lroundf((fabsf(targetDeg - cachedCurDeg) / speedDegPerSec) * 1000.0f);
  if (timeMs > 30000) timeMs = 30000;

  uint16_t pos = constrain((uint16_t)lroundf(targetDeg / 0.24f), 0, 1000);
  uint8_t p[4] = {
    (uint8_t)(pos & 0xFF), (uint8_t)(pos >> 8),
    (uint8_t)(timeMs & 0xFF), (uint8_t)(timeMs >> 8)
  };
  lxSend(id, LX_CMD_MOVE_TIME_WRITE, p, 4);
}

uint8_t stsChecksum(const uint8_t *buf, uint8_t lenField) {
  uint16_t sum = 0;
  for (uint8_t i = 2; i < 3 + lenField; i++) sum += buf[i];
  return (uint8_t)(~sum);
}

void stsSend(uint8_t id, uint8_t inst, const uint8_t *params, uint8_t paramLen, uint32_t baud) {
  ensureBusBaud(baud);
  uint8_t pkt[20];
  uint8_t lenField = 2 + paramLen;
  pkt[0] = STS_HEADER; pkt[1] = STS_HEADER;
  pkt[2] = id;         pkt[3] = lenField; pkt[4] = inst;
  for (uint8_t i = 0; i < paramLen; i++) pkt[5 + i] = params[i];
  pkt[5 + paramLen] = stsChecksum(pkt, lenField);

  while (Serial1.available()) Serial1.read();
  Serial1.write(pkt, 6 + paramLen);
  Serial1.flush();
}

bool stsReadResponse(uint8_t expectedId, uint8_t *outParams, uint8_t &outParamLen, uint32_t timeoutMs = 10) {
  uint32_t start = millis();
  uint8_t state = 0, buf[20], lenField = 0, idx = 0;
  while (millis() - start < timeoutMs) {
    if (!Serial1.available()) { delayMicroseconds(40); continue; }
    uint8_t b = Serial1.read();
    switch (state) {
      case 0: if (b == STS_HEADER) { buf[0] = b; state = 1; } break;
      case 1: if (b == STS_HEADER) { buf[1] = b; state = 2; } else state = 0; break;
      case 2: buf[2] = b; state = 3; break;
      case 3:
        lenField = b;
        if (lenField < 2 || lenField > 16) { state = 0; break; }
        buf[3] = b; idx = 4; state = 4;
        break;
      case 4:
        buf[idx++] = b;
        if (idx == 4 + lenField) {
          uint16_t sum = 0;
          for (uint8_t i = 2; i < idx - 1; i++) sum += buf[i];
          if (buf[idx - 1] == (uint8_t)(~sum) && buf[2] == expectedId) {
            outParamLen = lenField - 2;
            for (uint8_t i = 0; i < outParamLen; i++) outParams[i] = buf[5 + i];
            return true;
          }
          state = 0;
        }
        break;
    }
  }
  return false;
}

bool stsReadAngleDeg(uint8_t id, float &angleDeg) {
  uint8_t params[2] = { STS_REG_PRESENT_POS, 2 };
  uint8_t out[4], pLen = 0;

  stsSend(id, STS_INST_READ, params, 2, stsDetectedBaud);
  if (!stsReadResponse(id, out, pLen) || pLen < 2) {
    uint32_t other = (stsDetectedBaud == BAUD_LX16A) ? BAUD_STS_ALT : BAUD_LX16A;
    stsSend(id, STS_INST_READ, params, 2, other);
    if (!stsReadResponse(id, out, pLen) || pLen < 2) return false;
    stsDetectedBaud = other;
  }
  uint16_t raw = (uint16_t)out[0] | ((uint16_t)out[1] << 8);
  angleDeg = ((int32_t)raw - 2048) * (360.0f / 4096.0f);
  return true;
}

void stsMoveSpeed(uint8_t id, float targetDeg, float speedDegPerSec) {
  targetDeg = constrain(targetDeg, -180.0f, 180.0f);
  if (speedDegPerSec < 1.0f) speedDegPerSec = 90.0f;

  int32_t goalPos = constrain(2048 + lroundf(targetDeg * (4096.0f / 360.0f)), 0, 4095);
  uint16_t speedSteps = constrain((uint16_t)lroundf(speedDegPerSec * (4096.0f / 360.0f)), 1, 3400);

  uint8_t payload[7] = {
    STS_REG_GOAL_POS,
    (uint8_t)(goalPos & 0xFF), (uint8_t)(goalPos >> 8),
    0x00, 0x00,
    (uint8_t)(speedSteps & 0xFF), (uint8_t)(speedSteps >> 8)
  };
  stsSend(id, STS_INST_WRITE, payload, 7, stsDetectedBaud);
  uint8_t dummy[4], pLen = 0;
  stsReadResponse(id, dummy, pLen, 5);
}

void setServoTorque(uint8_t id, bool enable) {
  if (id == STS_ID) {
    uint8_t payload[2] = { STS_REG_TORQUE_ENABLE, (uint8_t)(enable ? 1 : 0) };
    stsSend(id, STS_INST_WRITE, payload, 2, stsDetectedBaud);
    uint8_t dummy[4], pLen = 0;
    stsReadResponse(id, dummy, pLen, 5);
  } else {
    uint8_t p = enable ? 1 : 0;
    lxSend(id, LX_CMD_LOAD_OR_UNLOAD_WRITE, &p, 1);
  }
}

bool setJointTorqueByIndex(size_t jIdx, bool enable) {
  if (jIdx >= NUM_JOINTS) return false;
  setServoTorque(DUM_U_JOINTS[jIdx].servo_id, enable);
  torqueEnabled[jIdx] = enable;
  return true;
}

bool setServoTorqueById(int64_t servoId, bool enable) {
  if (servoId == -1) {
    for (size_t i = 0; i < NUM_JOINTS; i++) {
      setJointTorqueByIndex(i, enable);
    }
    return true;
  }
  for (size_t i = 0; i < NUM_JOINTS; i++) {
    if ((int64_t)DUM_U_JOINTS[i].servo_id == servoId) {
      return setJointTorqueByIndex(i, enable);
    }
  }
  return false;
}

bool readServoDeg(uint8_t id, float &deg) {
  return (id == STS_ID) ? stsReadAngleDeg(id, deg) : lxReadAngleDeg(id, deg);
}

// ============================================================================
//                           MICRO-ROS ENTITIES & CALLBACKS
// ============================================================================

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rclc_executor_t executor;
rcl_timer_t timer;

rcl_publisher_t joint_state_pub;
rcl_subscription_t joint_cmd_sub;

sensor_msgs__msg__JointState state_msg;
sensor_msgs__msg__JointState cmd_msg;

#if USE_PER_MOTOR_SERVICES
  static constexpr size_t NUM_TORQUE_SERVICES = NUM_JOINTS + 1; // 7 motors + 1 "all"
  rcl_service_t torque_srvs[NUM_TORQUE_SERVICES];
  std_srvs__srv__SetBool_Request  torque_reqs[NUM_TORQUE_SERVICES];
  std_srvs__srv__SetBool_Response torque_ress[NUM_TORQUE_SERVICES];
  char torque_srv_names[NUM_TORQUE_SERVICES][32];
#else
  rcl_service_t torque_srv;
  example_interfaces__srv__AddTwoInts_Request  torque_req;
  example_interfaces__srv__AddTwoInts_Response torque_res;
#endif

enum AgentState {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};
AgentState agent_state = WAITING_AGENT;

#define EXECUTE_EVERY_N_MS(MS, X) do { \
  static int64_t init = -1; \
  if (init == -1) init = uxr_millis(); \
  if (uxr_millis() - init > MS) { X; init = uxr_millis(); } \
} while (0)

#define RCCHECK(fn) { \
  rcl_ret_t rc_ = (fn); \
  if (rc_ != RCL_RET_OK) { \
    Serial.printf("RCL error %d at line %d\n", (int)rc_, __LINE__); \
    return false; \
  } \
}

void allocateMessages() {
  sensor_msgs__msg__JointState__init(&state_msg);
  rosidl_runtime_c__String__assign(&state_msg.header.frame_id, "");
  rosidl_runtime_c__String__Sequence__init(&state_msg.name, NUM_JOINTS);
  rosidl_runtime_c__double__Sequence__init(&state_msg.position, NUM_JOINTS);
  rosidl_runtime_c__double__Sequence__init(&state_msg.velocity, NUM_JOINTS);
  rosidl_runtime_c__double__Sequence__init(&state_msg.effort, 0);

  for (size_t i = 0; i < NUM_JOINTS; i++) {
    rosidl_runtime_c__String__assign(&state_msg.name.data[i], DUM_U_JOINTS[i].name);
    state_msg.position.data[i] = 0.0;
    state_msg.velocity.data[i] = 0.0;
  }

  sensor_msgs__msg__JointState__init(&cmd_msg);
  cmd_msg.header.frame_id.data = (char *)malloc(32);
  cmd_msg.header.frame_id.capacity = 32;
  cmd_msg.header.frame_id.size = 0;
  cmd_msg.header.frame_id.data[0] = '\0';

  rosidl_runtime_c__String__Sequence__init(&cmd_msg.name, CMD_MAX_JOINTS);
  for (size_t i = 0; i < CMD_MAX_JOINTS; i++) {
    cmd_msg.name.data[i].data = (char *)malloc(64);
    cmd_msg.name.data[i].capacity = 64;
    cmd_msg.name.data[i].size = 0;
    cmd_msg.name.data[i].data[0] = '\0';
  }
  rosidl_runtime_c__double__Sequence__init(&cmd_msg.position, CMD_MAX_JOINTS);
  rosidl_runtime_c__double__Sequence__init(&cmd_msg.velocity, CMD_MAX_JOINTS);
  rosidl_runtime_c__double__Sequence__init(&cmd_msg.effort,   CMD_MAX_JOINTS);

#if USE_PER_MOTOR_SERVICES
  for (size_t i = 0; i < NUM_TORQUE_SERVICES; i++) {
    std_srvs__srv__SetBool_Request__init(&torque_reqs[i]);
    std_srvs__srv__SetBool_Response__init(&torque_ress[i]);
    torque_ress[i].message.data = (char *)malloc(64);
    torque_ress[i].message.capacity = 64;
    torque_ress[i].message.size = 0;
    torque_ress[i].message.data[0] = '\0';

    if (i < NUM_JOINTS) {
      snprintf(torque_srv_names[i], sizeof(torque_srv_names[i]),
               "/dum_u_motor_%u_torque", DUM_U_JOINTS[i].servo_id);
    } else {
      snprintf(torque_srv_names[i], sizeof(torque_srv_names[i]), "/dum_u_all_torque");
    }
  }
#else
  example_interfaces__srv__AddTwoInts_Request__init(&torque_req);
  example_interfaces__srv__AddTwoInts_Response__init(&torque_res);
#endif
}

void commandJoint(size_t jIdx, double targetRad, double velRadPerSec) {
  if (!torqueEnabled[jIdx]) return; // Do not move or re-enable a motor while torque is disabled

  const JointConfig &cfg = DUM_U_JOINTS[jIdx];
  float targetMotorDeg = cfg.zero_deg_in_motor + cfg.direction * ((float)targetRad * RAD_TO_DEG);

  float speedDegPerSec = cfg.default_speed_deg_s;
  if (fabs(velRadPerSec) > 0.005) {
    speedDegPerSec = fabsf((float)velRadPerSec * RAD_TO_DEG);
  }

  if (cfg.servo_id == STS_ID) {
    stsMoveSpeed(cfg.servo_id, targetMotorDeg, speedDegPerSec);
  } else {
    float curDeg = motorValid[jIdx] ? lastMotorDeg[jIdx] : cfg.zero_deg_in_motor;
    lxMoveWithCachedCurrent(cfg.servo_id, targetMotorDeg, speedDegPerSec, curDeg);
  }
}

void joint_cmd_callback(const void *msgin) {
  const sensor_msgs__msg__JointState *msg = (const sensor_msgs__msg__JointState *)msgin;
  if (msg == nullptr || msg->position.size == 0) return;

  if (msg->name.size > 0) {
    size_t count = (msg->name.size < msg->position.size) ? msg->name.size : msg->position.size;
    for (size_t k = 0; k < count; k++) {
      const char *inName = msg->name.data[k].data;
      if (inName == nullptr) continue;

      for (size_t j = 0; j < NUM_JOINTS; j++) {
        if (strcmp(inName, DUM_U_JOINTS[j].name) == 0) {
          double vel = (k < msg->velocity.size) ? msg->velocity.data[k] : 0.0;
          commandJoint(j, msg->position.data[k], vel);
          break;
        }
      }
    }
  } else if (msg->position.size >= NUM_JOINTS) {
    for (size_t j = 0; j < NUM_JOINTS; j++) {
      double vel = (j < msg->velocity.size) ? msg->velocity.data[j] : 0.0;
      commandJoint(j, msg->position.data[j], vel);
    }
  }
}

#if USE_PER_MOTOR_SERVICES
void per_motor_torque_callback(const void *req_in, void *res_in, void *context) {
  const auto *req = (const std_srvs__srv__SetBool_Request *)req_in;
  auto *res = (std_srvs__srv__SetBool_Response *)res_in;
  size_t idx = (size_t)(uintptr_t)context;
  bool enable = req->data;

  if (idx < NUM_JOINTS) {
    setJointTorqueByIndex(idx, enable);
    res->success = true;
    snprintf(res->message.data, res->message.capacity,
             "Motor ID %u torque %s", DUM_U_JOINTS[idx].servo_id, enable ? "enabled" : "disabled");
  } else {
    for (size_t i = 0; i < NUM_JOINTS; i++) {
      setJointTorqueByIndex(i, enable);
    }
    res->success = true;
    snprintf(res->message.data, res->message.capacity,
             "All motors torque %s", enable ? "enabled" : "disabled");
  }
  res->message.size = strlen(res->message.data);
  Serial.println(res->message.data);
}
#else
void torque_service_callback(const void *req_in, void *res_in) {
  const auto *req = (const example_interfaces__srv__AddTwoInts_Request *)req_in;
  auto *res = (example_interfaces__srv__AddTwoInts_Response *)res_in;

  int64_t servoId = req->a;       // 0..6, or -1 for all motors
  bool enable     = (req->b != 0); // 0 = disable, 1 = enable

  bool ok = setServoTorqueById(servoId, enable);
  res->sum = ok ? 1 : -1;

  if (ok) {
    Serial.printf("Torque %s for motor %lld\n", enable ? "ENABLED" : "DISABLED", (long long)servoId);
  } else {
    Serial.printf("Invalid servo ID %lld\n", (long long)servoId);
  }
}
#endif

void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
  (void)last_call_time;
  if (timer == nullptr) return;

  uint32_t nowMs = millis();
  float dtSec = (lastPollMs > 0 && nowMs > lastPollMs) ? ((nowMs - lastPollMs) / 1000.0f) : 0.05f;
  lastPollMs = nowMs;

  for (size_t i = 0; i < NUM_JOINTS; i++) {
    float deg = 0.0f;
    if (readServoDeg(DUM_U_JOINTS[i].servo_id, deg)) {
      float velDegS = motorValid[i] ? ((deg - lastMotorDeg[i]) / dtSec) : 0.0f;
      lastMotorDeg[i] = deg;
      motorValid[i]   = true;

      float jointDeg = (deg - DUM_U_JOINTS[i].zero_deg_in_motor) * DUM_U_JOINTS[i].direction;
      state_msg.position.data[i] = (double)(jointDeg * DEG_TO_RAD);
      state_msg.velocity.data[i] = (double)(velDegS * DUM_U_JOINTS[i].direction * DEG_TO_RAD);
    }
  }

  if (rmw_uros_epoch_synchronized()) {
    int64_t ns = rmw_uros_epoch_nanos();
    state_msg.header.stamp.sec     = (int32_t)(ns / 1000000000LL);
    state_msg.header.stamp.nanosec = (uint32_t)(ns % 1000000000LL);
  }

  rcl_publish(&joint_state_pub, &state_msg, NULL);
}

bool create_entities() {
  allocator = rcl_get_default_allocator();

  joint_state_pub = rcl_get_zero_initialized_publisher();
  joint_cmd_sub   = rcl_get_zero_initialized_subscription();
  timer           = rcl_get_zero_initialized_timer();
  executor        = rclc_executor_get_zero_initialized_executor();
  node            = rcl_get_zero_initialized_node();
#if USE_PER_MOTOR_SERVICES
  for (size_t i = 0; i < NUM_TORQUE_SERVICES; i++) {
    torque_srvs[i] = rcl_get_zero_initialized_service();
  }
#else
  torque_srv = rcl_get_zero_initialized_service();
#endif

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, NODE_NAME, "", &support));

  RCCHECK(rclc_publisher_init_default(
    &joint_state_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    JOINT_STATES_TOPIC));

  RCCHECK(rclc_subscription_init_default(
    &joint_cmd_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    JOINT_COMMANDS_TOPIC));

  const unsigned int timer_period_ms = 50; // 20 Hz
  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(timer_period_ms), timer_callback));

#if USE_PER_MOTOR_SERVICES
  for (size_t i = 0; i < NUM_TORQUE_SERVICES; i++) {
    RCCHECK(rclc_service_init_default(
      &torque_srvs[i],
      &node,
      ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, SetBool),
      torque_srv_names[i]));
  }
  const size_t numHandles = 2 + NUM_TORQUE_SERVICES;
#else
  RCCHECK(rclc_service_init_default(
    &torque_srv,
    &node,
    ROSIDL_GET_SRV_TYPE_SUPPORT(example_interfaces, srv, AddTwoInts),
    TORQUE_SERVICE_NAME));
  const size_t numHandles = 3;
#endif

  RCCHECK(rclc_executor_init(&executor, &support.context, numHandles, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &joint_cmd_sub, &cmd_msg, &joint_cmd_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

#if USE_PER_MOTOR_SERVICES
  for (size_t i = 0; i < NUM_TORQUE_SERVICES; i++) {
    RCCHECK(rclc_executor_add_service_with_context(
      &executor,
      &torque_srvs[i],
      &torque_reqs[i],
      &torque_ress[i],
      per_motor_torque_callback,
      (void *)(uintptr_t)i));
  }
#else
  RCCHECK(rclc_executor_add_service(
    &executor,
    &torque_srv,
    &torque_req,
    &torque_res,
    torque_service_callback));
#endif

  rmw_uros_sync_session(1000);
  return true;
}

void destroy_entities() {
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  (void)rcl_publisher_fini(&joint_state_pub, &node);
  (void)rcl_subscription_fini(&joint_cmd_sub, &node);
#if USE_PER_MOTOR_SERVICES
  for (size_t i = 0; i < NUM_TORQUE_SERVICES; i++) {
    (void)rcl_service_fini(&torque_srvs[i], &node);
  }
#else
  (void)rcl_service_fini(&torque_srv, &node);
#endif
  (void)rcl_timer_fini(&timer);
  (void)rclc_executor_fini(&executor);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(BAUD_LX16A, SERIAL_8N1, SERVO_RX_PIN, SERVO_TX_PIN);
  currentBusBaud = BAUD_LX16A;

  allocateMessages();
  delay(300);

  // Initialize servos
  for (size_t i = 0; i < NUM_JOINTS; i++) {
    float deg = 0.0f;
    if (readServoDeg(DUM_U_JOINTS[i].servo_id, deg)) {
      lastMotorDeg[i] = deg;
      motorValid[i]   = true;
    }
    setJointTorqueByIndex(i, true);
  }

  // Connect to Wi-Fi and configure UDP transport to micro-ROS agent
  Serial.printf("Connecting to Wi-Fi '%s'...\n", WIFI_SSID);
  set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);
  WiFi.setSleep(false);

  Serial.print("Wi-Fi connected! ESP32 IP: ");
  Serial.println(WiFi.localIP());
  Serial.printf("Waiting for micro-ROS agent at %s:%u...\n", AGENT_IP, AGENT_PORT);
}

void loop() {
  switch (agent_state) {
    case WAITING_AGENT:
      EXECUTE_EVERY_N_MS(500,
        agent_state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_AVAILABLE : WAITING_AGENT;
      );
      break;

    case AGENT_AVAILABLE:
      agent_state = create_entities() ? AGENT_CONNECTED : WAITING_AGENT;
      if (agent_state == WAITING_AGENT) {
        destroy_entities();
      } else {
        Serial.println("micro-ROS Agent connected!");
      }
      break;

    case AGENT_CONNECTED:
      EXECUTE_EVERY_N_MS(500,
        agent_state = (RMW_RET_OK == rmw_uros_ping_agent(50, 1)) ? AGENT_CONNECTED : AGENT_DISCONNECTED;
      );
      if (agent_state == AGENT_CONNECTED) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
      }
      break;

    case AGENT_DISCONNECTED:
      Serial.println("micro-ROS Agent disconnected. Reconnecting...");
      destroy_entities();
      agent_state = WAITING_AGENT;
      break;
  }
}