#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <WiFi.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/joint_state.h>
#include <std_srvs/srv/set_bool.h>

#include "config.h"
#include "arm_driver.h"

// The laptop's address on the current WiFi (check with `ipconfig` on Windows).
// Not WSL's 172.24.x.x address: the ESP32 cannot reach that. WSL must use
// networkingMode=mirrored so the agent in WSL answers on this address.
IPAddress AGENT_IP(192, 168, 0, 107);

// Topics: /assembly_station_joint_commands and /dum_e_joint_states.
#define CMD_TOPIC    "/assembly_station_joint_commands"
#define STATE_TOPIC  "/" ARM_NAME "_joint_states"
#define TORQUE_SRV   "/" ARM_NAME "_set_torque"

// Finger distance (m) -> servo angle (deg). Same logic as the reference
// code (gripperMetersToSg90Deg): clamp to the finger limits, straight line
// between the open and closed points, clamp to 0-180 deg.
static float gripper_m_to_deg(double m) {
  float posM = static_cast<float>(m);
  const float minM = fminf(GRIPPER_OPEN_M, GRIPPER_CLOSED_M);
  const float maxM = fmaxf(GRIPPER_OPEN_M, GRIPPER_CLOSED_M);
  posM = constrain(posM, minM, maxM);

  const float spanM = GRIPPER_CLOSED_M - GRIPPER_OPEN_M;
  if (fabsf(spanM) < 1e-6f) return constrain(GRIPPER_OPEN_DEG, 0.0f, 180.0f);

  const float t = (posM - GRIPPER_OPEN_M) / spanM;
  const float deg = GRIPPER_OPEN_DEG + t * (GRIPPER_CLOSED_DEG - GRIPPER_OPEN_DEG);
  return constrain(deg, 0.0f, 180.0f);
}

// Servo angle (deg) -> finger distance (m). Same logic as the reference
// code (sg90DegToGripperMeters): the result stays between open and closed.
static double gripper_deg_to_m(float deg) {
  const float spanDeg = GRIPPER_CLOSED_DEG - GRIPPER_OPEN_DEG;
  if (fabsf(spanDeg) < 1e-6f) return GRIPPER_OPEN_M;

  const float t = constrain((deg - GRIPPER_OPEN_DEG) / spanDeg, 0.0f, 1.0f);
  return GRIPPER_OPEN_M + t * (GRIPPER_CLOSED_M - GRIPPER_OPEN_M);
}

// Full URDF joint names.
#define JN(a, b) ARM_NAME "_" ARM_TAG "_" a "_" ARM_TAG "_" b "_joint"
static const char *JOINT_NAMES[NUM_JOINTS] = {
  JN("link1", "link2"),    // 0: Dynamixel ID 0
  JN("link2", "link3"),    // 1: Dynamixel ID 1
  JN("link3", "link4"),    // 2: Dynamixel ID 2
  JN("link4", "link5"),    // 3: Dynamixel ID 3
  JN("link5", "link6"),    // 4: Dynamixel ID 4
  JN("link6", "link7"),    // 5: Dynamixel ID 5
  JN("link7", "finger1")   // 6: 9g servo
};

ArmDriver arm;

#define NAME_CAP       64
#define FRAME_CAP      64
#define CMD_MAX_JOINTS 32

// Static JointState storage; no dynamic allocation during callbacks.
struct JointStateBuf {
  sensor_msgs__msg__JointState msg;
  rosidl_runtime_c__String names[CMD_MAX_JOINTS];
  char name_buf[CMD_MAX_JOINTS][NAME_CAP];
  double pos[CMD_MAX_JOINTS];
  double vel[CMD_MAX_JOINTS];
  double eff[CMD_MAX_JOINTS];
  char frame[FRAME_CAP];
};

static JointStateBuf cmd_buf, state_buf;

// fill_names = true: our 7 joints (for publishing states).
// fill_names = false: empty, room for CMD_MAX_JOINTS (for receiving).
static void init_joint_state(JointStateBuf &b, bool fill_names) {
  sensor_msgs__msg__JointState__init(&b.msg);
  const size_t cap = fill_names ? NUM_JOINTS : CMD_MAX_JOINTS;

  for (size_t i = 0; i < CMD_MAX_JOINTS; ++i) {
    b.names[i].data = b.name_buf[i];
    b.names[i].capacity = NAME_CAP;
    if (fill_names && i < NUM_JOINTS) {
      strncpy(b.name_buf[i], JOINT_NAMES[i], NAME_CAP - 1);
      b.name_buf[i][NAME_CAP - 1] = '\0';
      b.names[i].size = strlen(b.name_buf[i]);
    } else {
      b.name_buf[i][0] = '\0';
      b.names[i].size = 0;
    }
    b.pos[i] = 0.0;
    b.vel[i] = 0.0;
    b.eff[i] = 0.0;
  }

  b.msg.name.data = b.names;
  b.msg.name.capacity = cap;
  b.msg.name.size = fill_names ? NUM_JOINTS : 0;

  b.msg.position.data = b.pos;
  b.msg.position.capacity = cap;
  b.msg.position.size = fill_names ? NUM_JOINTS : 0;

  b.msg.velocity.data = b.vel;
  b.msg.velocity.capacity = cap;
  b.msg.velocity.size = 0;

  b.msg.effort.data = b.eff;
  b.msg.effort.capacity = cap;
  b.msg.effort.size = 0;

  b.frame[0] = '\0';
  b.msg.header.frame_id.data = b.frame;
  b.msg.header.frame_id.capacity = FRAME_CAP;
  b.msg.header.frame_id.size = 0;
}

rcl_subscription_t cmd_sub;
rcl_publisher_t state_pub;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t state_timer;
rcl_service_t torque_srv;
std_srvs__srv__SetBool_Request torque_req;
std_srvs__srv__SetBool_Response torque_res;
static char torque_msg[100];

// Connection health counters (avoids rmw_uros_ping_agent() bug on active UDP sessions)
static constexpr uint32_t SYNC_CHECK_INTERVAL_MS = 5000;
static constexpr uint8_t  MAX_SYNC_FAILS         = 5;
static constexpr uint8_t  MAX_PUB_FAILS          = 50;

static uint32_t lastAgentCheckMs = 0;
static uint32_t lastSyncCheckMs  = 0;
static uint32_t lastWifiRetryMs  = 0;
static uint8_t  syncFailCount    = 0;
static uint8_t  pubFailCount     = 0;

// On failure, report and return false so loop() can retry (no hang).
#define RCCHECK(fn) \
  { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { \
      Serial.printf("micro-ROS error %d at line %d\n", (int)rc, __LINE__); \
      return false; } }
#define RCSOFTCHECK(fn) \
  { rcl_ret_t rc = fn; (void)rc; }

static bool starts_with_dum_e(const rosidl_runtime_c__String &s) {
  static const char prefix[] = ARM_NAME "_";
  const size_t n = sizeof(prefix) - 1;
  return s.size >= n && strncmp(s.data, prefix, n) == 0;
}

// Match incoming commands by full joint name. Partial joint commands are OK.
// Names of the other arm (dum_u_...) are skipped silently.
void joint_cmd_callback(const void *msgin) {
  const auto *msg = static_cast<const sensor_msgs__msg__JointState *>(msgin);
  const size_t n = msg->name.size < msg->position.size
                     ? msg->name.size : msg->position.size;
  int used = 0;

  for (size_t i = 0; i < n; ++i) {
    const auto &name = msg->name.data[i];
    if (!starts_with_dum_e(name)) continue;  // other arm: not ours

    bool found = false;
    for (int joint = 0; joint < NUM_JOINTS; ++joint) {
      if (strlen(JOINT_NAMES[joint]) == name.size &&
          strncmp(name.data, JOINT_NAMES[joint], name.size) == 0) {
        found = true;
        // ROS sends radians (gripper: metres); the driver works in degrees.
        const double value = msg->position.data[i];
        if (!isnan(value)) {
          const float deg = (joint == SERVO_JOINT)
              ? gripper_m_to_deg(value)
              : static_cast<float>(value * RAD_TO_DEG);
          arm.setGoal(joint, deg);
          ++used;
        }
        break;
      }
    }
    if (!found) {
      Serial.printf("Unknown dum_e joint name: %.*s\n",
                    static_cast<int>(name.size), name.data);
    }
  }
  Serial.printf("Command received: %u names, %d used for dum_e\n",
                static_cast<unsigned>(msg->name.size), used);
}

// data: true enables torque, data: false disables it.
void torque_callback(const void *reqin, void *resout) {
  const auto *req = static_cast<const std_srvs__srv__SetBool_Request *>(reqin);
  auto *res = static_cast<std_srvs__srv__SetBool_Response *>(resout);

  Serial.printf("Torque request received: %s\n", req->data ? "ON" : "OFF");
  res->success = arm.setTorqueAll(req->data);

  snprintf(torque_msg, sizeof(torque_msg), "Torque %s %s: %s",
           req->data ? "enable" : "disable",
           res->success ? "confirmed" : "NOT confirmed",
           arm.torqueReport());
  res->message.data = torque_msg;
  res->message.size = strlen(torque_msg);
  res->message.capacity = sizeof(torque_msg);
}

// Publish at 20 Hz, polling one Dynamixel per tick so that slow or missing
// replies do not starve the service and command callbacks.
void state_timer_callback(rcl_timer_t *timer, int64_t) {
  if (timer == nullptr) return;

  static uint8_t next = 0;
  // The driver reports degrees; ROS joint states are in radians.
  state_buf.pos[next] = arm.readPosition(next) * DEG_TO_RAD;
  next = (next + 1) % NUM_DXL_JOINTS;
  state_buf.pos[SERVO_JOINT] = gripper_deg_to_m(arm.readPosition(SERVO_JOINT));

  // Real time stamp (synced with the agent's clock). MoveIt ignores joint
  // states stamped 0 as too old.
  if (rmw_uros_epoch_synchronized()) {
    const int64_t ns = rmw_uros_epoch_nanos();
    state_buf.msg.header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
    state_buf.msg.header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  }

  if (rcl_publish(&state_pub, &state_buf.msg, nullptr) == RCL_RET_OK) {
    pubFailCount = 0;
  } else {
    if (pubFailCount < 255) pubFailCount++;
  }
}

// Create node, topics, service, timer and executor. Returns false on error.
bool create_entities() {
  allocator = rcl_get_default_allocator();
  cmd_sub = rcl_get_zero_initialized_subscription();
  state_pub = rcl_get_zero_initialized_publisher();
  torque_srv = rcl_get_zero_initialized_service();
  state_timer = rcl_get_zero_initialized_timer();
  executor = rclc_executor_get_zero_initialized_executor();
  node = rcl_get_zero_initialized_node();

  RCCHECK(rclc_support_init(&support, 0, nullptr, &allocator));
  RCCHECK(rclc_node_init_default(&node, ARM_NAME "_bridge", "", &support));

  const rosidl_message_type_support_t *type =
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState);

  RCCHECK(rclc_subscription_init_default(&cmd_sub, &node, type, CMD_TOPIC));
  RCCHECK(rclc_publisher_init_default(&state_pub, &node, type, STATE_TOPIC));
  RCCHECK(rclc_service_init_default(
      &torque_srv, &node,
      ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, SetBool), TORQUE_SRV));
  RCCHECK(rclc_timer_init_default(
      &state_timer, &support, RCL_MS_TO_NS(50), state_timer_callback));

  // 3 handles: joint commands (arm + gripper), torque service, state timer.
  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCCHECK(rclc_executor_add_subscription(
      &executor, &cmd_sub, &cmd_buf.msg, &joint_cmd_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_service(
      &executor, &torque_srv, &torque_req, &torque_res, &torque_callback));
  RCCHECK(rclc_executor_add_timer(&executor, &state_timer));

  // Sync the clock with the agent, for real joint-state time stamps.
  if (rmw_uros_sync_session(1000) != RMW_RET_OK) {
    Serial.println("Time sync with agent failed; stamps stay 0 for now");
  }
  return true;
}

// Free everything so create_entities() can run again after a reconnect.
void destroy_entities() {
  rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);

  RCSOFTCHECK(rcl_subscription_fini(&cmd_sub, &node));
  RCSOFTCHECK(rcl_publisher_fini(&state_pub, &node));
  RCSOFTCHECK(rcl_service_fini(&torque_srv, &node));
  RCSOFTCHECK(rcl_timer_fini(&state_timer));
  RCSOFTCHECK(rclc_executor_fini(&executor));
  RCSOFTCHECK(rcl_node_fini(&node));
  RCSOFTCHECK(rclc_support_fini(&support));
}

enum AgentState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED,
                  AGENT_DISCONNECTED };
static AgentState agent_state = WAITING_AGENT;

void setup() {
  Serial.begin(115200);
  delay(1000);

  init_joint_state(state_buf, true);
  init_joint_state(cmd_buf, false);

  std_srvs__srv__SetBool_Request__init(&torque_req);
  std_srvs__srv__SetBool_Response__init(&torque_res);
  torque_msg[0] = '\0';
  torque_res.message.data = torque_msg;
  torque_res.message.capacity = sizeof(torque_msg);
  torque_res.message.size = 0;

  arm.begin();
#if TORQUE_ON_AT_BOOT
  arm.setTorqueAll(true);
#endif

  set_microros_wifi_transports(
      const_cast<char *>(WIFI_SSID),
      const_cast<char *>(WIFI_PASSWORD),
      AGENT_IP, AGENT_PORT);
  WiFi.setSleep(false);

  Serial.printf("WiFi connected, ESP32 IP %s. Looking for agent at %s:%d\n",
                WiFi.localIP().toString().c_str(),
                AGENT_IP.toString().c_str(), AGENT_PORT);
}

void loop() {
  const uint32_t nowMs = millis();

  // Recover Wi-Fi cleanly before attempting micro-ROS communication
  if (WiFi.status() != WL_CONNECTED) {
    if (agent_state == AGENT_CONNECTED) {
      Serial.println("Wi-Fi lost. Disconnecting micro-ROS...");
      destroy_entities();
      agent_state = WAITING_AGENT;
    }
    if (nowMs - lastWifiRetryMs >= 5000) {
      lastWifiRetryMs = nowMs;
      Serial.println("Reconnecting Wi-Fi...");
      WiFi.reconnect();
    }
    return;
  }

  switch (agent_state) {
    case WAITING_AGENT:
      if (nowMs - lastAgentCheckMs >= 1000) {
        lastAgentCheckMs = nowMs;
        if (rmw_uros_ping_agent(200, 2) == RMW_RET_OK) {
          agent_state = AGENT_AVAILABLE;
        } else {
          Serial.println("micro-ROS agent not reachable yet, retrying...");
        }
      }
      break;

    case AGENT_AVAILABLE:
      if (create_entities()) {
        syncFailCount   = 0;
        pubFailCount    = 0;
        lastSyncCheckMs = millis();
        agent_state     = AGENT_CONNECTED;
        Serial.println("dum_e micro-ROS arm bridge ready.");
      } else {
        destroy_entities();
        agent_state = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED:
      RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));

      if (pubFailCount >= MAX_PUB_FAILS) {
        agent_state = AGENT_DISCONNECTED;
        break;
      }

      // Periodically sync time over the active session to detect an offline agent
      // without calling rmw_uros_ping_agent() on an active Wi-Fi UDP session.
      if (millis() - lastSyncCheckMs >= SYNC_CHECK_INTERVAL_MS) {
        lastSyncCheckMs = millis();
        if (rmw_uros_sync_session(500) == RMW_RET_OK) {
          syncFailCount = 0;
        } else {
          syncFailCount++;
          if (syncFailCount >= MAX_SYNC_FAILS) {
            agent_state = AGENT_DISCONNECTED;
          }
        }
      }
      break;

    case AGENT_DISCONNECTED:
      Serial.printf("micro-ROS lost (pubFails=%u, syncFails=%u, wifi=%d). Reconnecting...\n",
                    pubFailCount, syncFailCount, (int)WiFi.status());
      destroy_entities();
      agent_state = WAITING_AGENT;
      lastAgentCheckMs = millis();
      break;
  }
}