#pragma once
#include <Arduino.h>

// Testing on the "Dane" network. CDED settings kept for switching back:
// #define WIFI_SSID    "CDED"
// #define WIFI_PASSWORD "cded@123#@!"
#define WIFI_SSID       "Dane"
#define WIFI_PASSWORD   "123456789"
#define AGENT_PORT      8888

#define ARM_NAME        "dum_e"
#define ARM_TAG         "DUM-E"

// Joints 0-5 are Dynamixel AX-12A (joint number = Dynamixel ID 0-5).
// Joint 6 is the 9g micro servo.
#define NUM_DXL_JOINTS  6
#define NUM_JOINTS      7
#define SERVO_JOINT     6

// ---- Dynamixel AX-12A bus ----
// Direct UART packet communication; no Dynamixel2Arduino and no direction pin.
#define DXL_SERIAL      Serial1
#define DXL_RX_PIN      16
#define DXL_TX_PIN      17
#define DXL_BAUDRATE    1000000
#define DXL_PROTOCOL    1.0f
static const uint8_t DXL_IDS[NUM_DXL_JOINTS] = {0, 1, 2, 3, 4, 5};

// Moving Speed, 1-1023, units of about 0.111 rpm. 60 = about 6.7 rpm
// (about 40 deg/s). NEVER use 0: on the AX-12A, 0 means full speed.
// Raise it slowly if the arm is too slow; lower it if joints overload.
#define DXL_MOVING_SPEED  60
// Torque Limit, 0-1023 (1023 = 100%). Re-written on every torque enable,
// because an overload shutdown sets it to 0.
#define DXL_TORQUE_LIMIT  1023

// ---- 9g micro servo ----
#define SERVO_PIN       18
#define SERVO_MIN_US    500
#define SERVO_MAX_US    2400

// Gripper (joint 6) is a prismatic joint: parallel fingers that slide.
// On ROS it is a DISTANCE in metres (finger1_joint), limits from the
// SRDF (assembly_station.srdf): open = 0.0, close = 0.0287.
#define GRIPPER_OPEN_M      0.0f
#define GRIPPER_CLOSED_M    0.0287f
// Servo angles (0-180 deg) at those two finger positions. Distance and
// angle are converted with a straight line between these two points.
// Calibrate: send 0.0 and 0.0287, adjust these until the fingers are
// really fully open / closed.
#define GRIPPER_OPEN_DEG    90.0f
#define GRIPPER_CLOSED_DEG  30.0f

// Switch Dynamixel torque on at power-up (each joint holds where it is).
#define TORQUE_ON_AT_BOOT   1

// Hardware angle (0-300 deg, AX-12A frame) that counts as 0 deg.
// Indexed by joint (joint number = Dynamixel ID).
// Joint 0 (first joint) and ID 4 zero at 240 deg, the rest at 150 deg.
// Note: a 240 deg zero leaves only +60 deg of travel above zero
// (and -240 deg below), because the AX-12A stops at 300 deg.
static const float DXL_ZERO_OFFSET_DEG[NUM_DXL_JOINTS] = {
  240.0f, 150.0f, 150.0f, 150.0f, 240.0f, 150.0f
};
