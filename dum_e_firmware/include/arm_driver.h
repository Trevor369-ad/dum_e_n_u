#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>  // library stays in the project; the gripper now uses raw LEDC PWM
#include "config.h"

// One interface for all seven joints:
// 0..5 = Dynamixel AX-12A, 6 = 9g PWM servo.
class ArmDriver {
public:
  void begin();
  void setGoal(uint8_t joint, float degrees);
  float readPosition(uint8_t joint);
  bool setTorqueAll(bool on);

  // Gripper (joint 6, 9g PWM servo), reached through setGoal(SERVO_JOINT).
  // Works whether or not the Dynamixel torque is on.
  void setGripper(float degrees);

  // After setTorqueAll(): text like "0:off 1:off 2:ON 3:? ..." showing what
  // each servo's Torque Enable register read back as (? = no reply).
  const char *torqueReport() const { return torque_report_; }

private:
  bool readByte(uint8_t id, uint8_t address, uint8_t &value);
  bool readPacket(uint8_t *buf, size_t cap, size_t &len);
  bool transact(const uint8_t *packet, size_t len,
                uint8_t *reply, size_t replyLen);
  bool readDxlPosition(uint8_t id, uint16_t &position, uint8_t &error);
  bool writeRegister(uint8_t id, uint8_t address,
                     const uint8_t *data, uint8_t count, uint8_t &error);
  bool setTorque(uint8_t id, bool on);
  bool setSpeed(uint8_t id, uint16_t speed);

  // Gripper PWM, driven directly through the ESP32 LEDC peripheral.
  void gripperInitPwm();
  void gripperWriteDuty(uint32_t duty);
  void gripperWriteAngle(float degrees);

  bool torque_enabled_ = false;
  bool gripper_active_ = false;  // true while PWM pulses are being sent
  float servo_deg_ = GRIPPER_OPEN_DEG;
  char torque_report_[64] = "";
  uint16_t last_dxl_position_[NUM_DXL_JOINTS] = {512, 512, 512, 512, 512, 512};
};