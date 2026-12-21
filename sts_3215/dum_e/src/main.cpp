#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <stdio.h>
#include <string.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <WiFi.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/joint_state.h>
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
#include "secrets.h"

// Include your STS Motor library here
#include <SCServo.h>
// SMS_STS st;

#define LED_PIN 2


// ---------------- ROS 2 Topics ----------------
#define NODE_NAME            "dum_e_servo_controller"
#define JOINT_COMMANDS_TOPIC "/assembly_station_joint_commands" // SUBSCRIBE (all arms, ~16 joints)
#define JOINT_STATES_TOPIC   "/dum_e_joint_states"              // PUBLISH   (dum_e only, 7 joints)

// ---------------- Joint Table (dum_e only) ----------------
static constexpr size_t NUM_JOINTS      = 7;   // 6 revolute STS + 1 prismatic gripper
static constexpr size_t GRIPPER_INDEX   = 6;
static constexpr size_t CMD_MAX_JOINTS  = 32;  // Room for ~16 joints with headroom
static constexpr size_t CMD_NAME_CAP    = 64;  // Max chars per joint name incl. '\0'

const char * JOINT_NAMES[NUM_JOINTS] = {
  "dum_e_DUM-E_link1_DUM-E_link2_joint",   // STS motor ID 0
  "dum_e_DUM-E_link2_DUM-E_link3_joint",   // STS motor ID 1
  "dum_e_DUM-E_link3_DUM-E_link4_joint",   // STS motor ID 2
  "dum_e_DUM-E_link4_DUM-E_link5_joint",   // STS motor ID 3
  "dum_e_DUM-E_link5_DUM-E_link6_joint",   // STS motor ID 4
  "dum_e_DUM-E_link6_DUM-E_link7_joint",   // STS motor ID 5
  "dum_e_DUM-E_link7_DUM-E_finger1_joint"  // SG90 gripper (PWM, not a bus motor)
};

// ---------------- SG90 Gripper Config ----------------
// SG90 signal wire -> GPIO 25, power from external 5V (common GND with the ESP32).
static constexpr int      SG90_PWM_PIN      = 25;
static constexpr uint8_t  SG90_LEDC_CHANNEL = 0;     // Only used on ESP32 Arduino core < 3.0
static constexpr uint32_t SG90_PWM_FREQ_HZ  = 50;
static constexpr uint8_t  SG90_PWM_RES_BITS = 16;
static constexpr uint32_t SG90_MIN_PULSE_US = 500;   // Pulse width at 0 deg
static constexpr uint32_t SG90_MAX_PULSE_US = 2400;  // Pulse width at 180 deg

// URDF prismatic joint (meters) -> SG90 angle (degrees). Must match the URDF limits.
static constexpr float GRIPPER_OPEN_POS_M   = 0.0f;
static constexpr float GRIPPER_CLOSE_POS_M  = 0.03f;
static constexpr float SG90_OPEN_ANGLE_DEG  = 70.0f;  // swap 70/0 if your gripper is inverted
static constexpr float SG90_CLOSE_ANGLE_DEG = 0.0f;

float sg90CurrentDeg = SG90_OPEN_ANGLE_DEG;

// Micro-ROS objects
rcl_subscription_t subscriber;
rcl_publisher_t publisher;
sensor_msgs__msg__JointState command_msg;
sensor_msgs__msg__JointState state_msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

// Helper macros for error checking
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void error_loop(){
  while(1){
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100);
  }
}

// ---------------------------------------------------------
// SG90 GRIPPER DRIVER
// ---------------------------------------------------------
void sg90InitPwm() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(SG90_PWM_PIN, SG90_PWM_FREQ_HZ, SG90_PWM_RES_BITS);
#else
  ledcSetup(SG90_LEDC_CHANNEL, SG90_PWM_FREQ_HZ, SG90_PWM_RES_BITS);
  ledcAttachPin(SG90_PWM_PIN, SG90_LEDC_CHANNEL);
#endif
}

void sg90WriteDuty(uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(SG90_PWM_PIN, duty);
#else
  ledcWrite(SG90_LEDC_CHANNEL, duty);
#endif
}

void sg90WriteAngleDeg(float angleDeg) {
  angleDeg = constrain(angleDeg, 0.0f, 180.0f);
  float pulseUs = SG90_MIN_PULSE_US + (angleDeg / 180.0f) * (float)(SG90_MAX_PULSE_US - SG90_MIN_PULSE_US);
  const float periodUs = 1000000.0f / (float)SG90_PWM_FREQ_HZ;
  const uint32_t maxDuty = (1UL << SG90_PWM_RES_BITS) - 1;
  uint32_t duty = (uint32_t)lroundf((pulseUs / periodUs) * (float)maxDuty);
  sg90WriteDuty(duty);
}

// Prismatic position (m) -> SG90 angle (deg)
float gripperMetersToSg90Deg(float posM) {
  float minM = fminf(GRIPPER_OPEN_POS_M, GRIPPER_CLOSE_POS_M);
  float maxM = fmaxf(GRIPPER_OPEN_POS_M, GRIPPER_CLOSE_POS_M);
  posM = constrain(posM, minM, maxM);

  float spanM = GRIPPER_CLOSE_POS_M - GRIPPER_OPEN_POS_M;
  if (fabsf(spanM) < 1e-6f) return constrain(SG90_OPEN_ANGLE_DEG, 0.0f, 180.0f);

  float t = (posM - GRIPPER_OPEN_POS_M) / spanM;
  float deg = SG90_OPEN_ANGLE_DEG + t * (SG90_CLOSE_ANGLE_DEG - SG90_OPEN_ANGLE_DEG);
  return constrain(deg, 0.0f, 180.0f);
}

// SG90 angle (deg) -> prismatic position (m), used for state feedback
float sg90DegToGripperMeters(float angleDeg) {
  float spanDeg = SG90_CLOSE_ANGLE_DEG - SG90_OPEN_ANGLE_DEG;
  if (fabsf(spanDeg) < 1e-6f) return GRIPPER_OPEN_POS_M;

  float t = constrain((angleDeg - SG90_OPEN_ANGLE_DEG) / spanDeg, 0.0f, 1.0f);
  return GRIPPER_OPEN_POS_M + t * (GRIPPER_CLOSE_POS_M - GRIPPER_OPEN_POS_M);
}

// ---------------------------------------------------------
// MESSAGE ALLOCATION
// ---------------------------------------------------------
void allocateMessages() {
  // ---- Command message (subscribed): sized for the full assembly_station joint list ----
  sensor_msgs__msg__JointState__init(&command_msg);

  // header.frame_id needs a buffer too, or deserialization of the header fails
  command_msg.header.frame_id.data = (char *)malloc(CMD_NAME_CAP);
  command_msg.header.frame_id.capacity = CMD_NAME_CAP;
  command_msg.header.frame_id.size = 0;
  command_msg.header.frame_id.data[0] = '\0';

  rosidl_runtime_c__String__Sequence__init(&command_msg.name, CMD_MAX_JOINTS);
  for (size_t i = 0; i < CMD_MAX_JOINTS; i++) {
    command_msg.name.data[i].data = (char *)malloc(CMD_NAME_CAP);
    command_msg.name.data[i].capacity = CMD_NAME_CAP;
    command_msg.name.data[i].size = 0;
    command_msg.name.data[i].data[0] = '\0';
  }
  rosidl_runtime_c__double__Sequence__init(&command_msg.position, CMD_MAX_JOINTS);
  rosidl_runtime_c__double__Sequence__init(&command_msg.velocity, CMD_MAX_JOINTS);
  rosidl_runtime_c__double__Sequence__init(&command_msg.effort,   CMD_MAX_JOINTS);

  // ---- State message (published): all 7 dum_u joints ----
  sensor_msgs__msg__JointState__init(&state_msg);
  rosidl_runtime_c__String__assign(&state_msg.header.frame_id, "");
  rosidl_runtime_c__String__Sequence__init(&state_msg.name, NUM_JOINTS);
  rosidl_runtime_c__double__Sequence__init(&state_msg.position, NUM_JOINTS);
  rosidl_runtime_c__double__Sequence__init(&state_msg.velocity, NUM_JOINTS);
  rosidl_runtime_c__double__Sequence__init(&state_msg.effort, 0);

  for (size_t i = 0; i < NUM_JOINTS; i++) {
    rosidl_runtime_c__String__assign(&state_msg.name.data[i], JOINT_NAMES[i]);
    state_msg.position.data[i] = 0.0;
    state_msg.velocity.data[i] = 0.0;
  }
  state_msg.position.data[GRIPPER_INDEX] = (double)sg90DegToGripperMeters(sg90CurrentDeg);
}

// ---------------------------------------------------------
// SUBSCRIBER CALLBACK: /assembly_station_joint_commands
// ---------------------------------------------------------
void command_callback(const void * msgin)
{
  const sensor_msgs__msg__JointState * msg = (const sensor_msgs__msg__JointState *)msgin;
  if (msg == nullptr) return;

  size_t count = (msg->name.size < msg->position.size) ? msg->name.size : msg->position.size;

  for (size_t i = 0; i < count; i++) {
    const char * in_name = msg->name.data[i].data;
    if (in_name == nullptr) continue;

    // Find this joint in our table. Joints that belong to other arms are ignored.
    int j = -1;
    for (size_t k = 0; k < NUM_JOINTS; k++) {
      if (strcmp(in_name, JOINT_NAMES[k]) == 0) { j = (int)k; break; }
    }
    if (j < 0) continue;

    double value = msg->position.data[i];

    // ---- Gripper (prismatic joint, value is in meters) ----
    if ((size_t)j == GRIPPER_INDEX) {
      sg90CurrentDeg = gripperMetersToSg90Deg((float)value);
      sg90WriteAngleDeg(sg90CurrentDeg);
      state_msg.position.data[j] = (double)sg90DegToGripperMeters(sg90CurrentDeg);
      continue;
    }

    // ---- Revolute STS joints (value is in radians, motor ID == table index) ----
    int motor_id = j;
    double degree_angle = value * (180.0 / PI);

    // Safely clamp and convert to raw STS 0-4095
    degree_angle = constrain(degree_angle, 0.0, 360.0);
    int raw_pos = (int)((4095.0 * degree_angle) / 360.0);
    (void)motor_id; (void)raw_pos;

    // FIRE COMMAND TO HARDWARE SERIAL
    // st.WritePosEx(motor_id, raw_pos, 800, 50);

    // Open-loop feedback until real encoder reads are added
    state_msg.position.data[j] = value;
  }
}

// ---------------------------------------------------------
// TIMER CALLBACK: publish /dum_u_joint_states
// ---------------------------------------------------------
void timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
  RCLC_UNUSED(last_call_time);
  if (timer != NULL) {
    // Gripper position is open-loop (last commanded). Replace the STS entries
    // with real encoder reads when you wire those up.
    state_msg.position.data[GRIPPER_INDEX] = (double)sg90DegToGripperMeters(sg90CurrentDeg);
    RCSOFTCHECK(rcl_publish(&publisher, &state_msg, NULL));
  }
}

// ---------------------------------------------------------
// SETUP & LOOP
// ---------------------------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);

  // Gripper: start open
  sg90InitPwm();
  sg90CurrentDeg = gripperMetersToSg90Deg(GRIPPER_OPEN_POS_M);
  sg90WriteAngleDeg(sg90CurrentDeg);

  // Setup Hardware Serial for STS Motors here
  // Serial1.begin(1000000, SERIAL_8N1, RX_PIN, TX_PIN);
  // st.pSerial = &Serial1;

  // Connect to Wi-Fi and micro-ROS Agent
  set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);
  WiFi.setSleep(false);
  delay(2000);

  allocator = rcl_get_default_allocator();

  // Allocate message memory BEFORE the executor starts receiving data
  allocateMessages();

  // Create Node
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, NODE_NAME, "", &support));

  // Subscriber: commands for the whole assembly station
  RCCHECK(rclc_subscription_init_default(
    &subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    JOINT_COMMANDS_TOPIC));

  // Publisher: dum_u joint states
  RCCHECK(rclc_publisher_init_default(
    &publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    JOINT_STATES_TOPIC));

  // 20Hz timer for the publisher (50ms)
  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(50), timer_callback));

  // Create Executor
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &command_msg, &command_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  digitalWrite(LED_PIN, HIGH); // LED stays ON when setup is complete
}

void loop() {
  delay(10);
  // Spin the executor to handle ROS callbacks over Wi-Fi
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
}