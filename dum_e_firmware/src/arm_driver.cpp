#include "arm_driver.h"

// AX-12A Protocol 1.0 control-table addresses.
static constexpr uint8_t REG_TORQUE_ENABLE = 0x18;
static constexpr uint8_t REG_GOAL_POSITION = 0x1E;
static constexpr uint8_t REG_MOVING_SPEED  = 0x20;
static constexpr uint8_t REG_TORQUE_LIMIT  = 0x22;
static constexpr uint8_t REG_PRESENT_POS   = 0x24;

static constexpr uint32_t DXL_IO_TIMEOUT_MS = 10;
static constexpr uint16_t DEFAULT_DXL_SPEED = DXL_MOVING_SPEED;  // config.h

// Gripper PWM (9g servo) through the raw LEDC peripheral, 50 Hz, 16-bit.
// The channel number is only used on Arduino-ESP32 core 2.x.
static constexpr int      GRIPPER_LEDC_CHANNEL = 0;
static constexpr uint32_t GRIPPER_PWM_FREQ_HZ  = 50;
static constexpr uint8_t  GRIPPER_PWM_RES_BITS = 16;

// Reads one Protocol 1.0 packet: FF FF ID LENGTH ...LENGTH bytes.
bool ArmDriver::readPacket(uint8_t *buf, size_t cap, size_t &len) {
  const uint32_t start = millis();
  len = 0;

  while ((millis() - start) < DXL_IO_TIMEOUT_MS) {
    if (!DXL_SERIAL.available()) {
      delayMicroseconds(50);
      continue;
    }
    const uint8_t b = static_cast<uint8_t>(DXL_SERIAL.read());

    if (len < 2 && b != 0xFF) { len = 0; continue; }  // wait for header
    if (len == 2 && b == 0xFF) continue;              // extra header byte
    buf[len++] = b;

    if (len == 4 && (b < 2 || static_cast<size_t>(b) + 4 > cap)) {
      len = 0;
      continue;
    }
    if (len >= 4 && len == static_cast<size_t>(buf[3]) + 4) return true;
  }
  return false;
}

// Sends a packet and waits for the status reply. Works with or without
// a TX echo: a received copy of our own packet is skipped.
bool ArmDriver::transact(const uint8_t *packet, size_t len,
                         uint8_t *reply, size_t replyLen) {
  while (DXL_SERIAL.available()) DXL_SERIAL.read();

  DXL_SERIAL.write(packet, len);
  DXL_SERIAL.flush();

  uint8_t rx[16];
  size_t n = 0;
  bool echoSeen = false;

  while (readPacket(rx, sizeof(rx), n)) {
    if (n == len && memcmp(rx, packet, len) == 0) {
      echoSeen = true;
      continue;
    }

    uint8_t sum = 0;
    for (size_t i = 2; i + 1 < n; ++i) sum += rx[i];

    if (n != replyLen || rx[2] != packet[2] ||
        rx[n - 1] != static_cast<uint8_t>(~sum)) {
      break;
    }
    memcpy(reply, rx, n);
    return true;
  }

  Serial.printf("Dynamixel %u: no valid reply (echo %s)\n",
                packet[2], echoSeen ? "seen" : "not seen");
  return false;
}

bool ArmDriver::readDxlPosition(uint8_t id, uint16_t &position, uint8_t &error) {
  uint8_t packet[8] = {0xFF, 0xFF, id, 0x04, 0x02,
                       REG_PRESENT_POS, 0x02, 0x00};

  uint8_t sum = 0;
  for (uint8_t i = 2; i < 7; ++i) sum += packet[i];
  packet[7] = static_cast<uint8_t>(~sum);

  uint8_t reply[8];
  if (!transact(packet, sizeof(packet), reply, sizeof(reply))) return false;

  error = reply[4];
  position = static_cast<uint16_t>(reply[5]) |
             (static_cast<uint16_t>(reply[6]) << 8);

  if (error != 0) {
    Serial.printf("Dynamixel %u: status error 0x%02X\n", id, error);
  }
  return true;
}

bool ArmDriver::writeRegister(uint8_t id, uint8_t address,
                              const uint8_t *data, uint8_t count,
                              uint8_t &error) {
  uint8_t packet[16];
  const size_t packetLength = 7 + count;

  if (count > 9) return false;

  packet[0] = 0xFF;
  packet[1] = 0xFF;
  packet[2] = id;
  packet[3] = count + 3;  // address + data bytes + instruction/checksum
  packet[4] = 0x03;       // WRITE instruction
  packet[5] = address;

  for (uint8_t i = 0; i < count; ++i) packet[6 + i] = data[i];

  uint8_t sum = 0;
  for (uint8_t i = 2; i < 6 + count; ++i) sum += packet[i];
  packet[6 + count] = static_cast<uint8_t>(~sum);

  // AX-12A write acknowledgement has no parameters: 6-byte status packet.
  uint8_t reply[6];
  if (!transact(packet, packetLength, reply, sizeof(reply))) return false;

  error = reply[4];
  if (error != 0) {
    Serial.printf("Dynamixel %u: write status error 0x%02X%s\n", id, error,
                  (error & 0x20) ? " (OVERLOAD: torque cut; re-enable torque)"
                                 : "");
  }
  return true;
}

bool ArmDriver::setTorque(uint8_t id, bool on) {
  const uint8_t value = on ? 1 : 0;  // 1 = torque on, 0 = torque off
  uint8_t error = 0;
  return writeRegister(id, REG_TORQUE_ENABLE, &value, 1, error) && error == 0;
}

bool ArmDriver::setSpeed(uint8_t id, uint16_t speed) {
  if (speed > 1023) speed = 1023;
  const uint8_t data[2] = {
    static_cast<uint8_t>(speed & 0xFF),
    static_cast<uint8_t>(speed >> 8)
  };
  uint8_t error = 0;
  return writeRegister(id, REG_MOVING_SPEED, data, 2, error) && error == 0;
}

void ArmDriver::begin() {
  DXL_SERIAL.begin(DXL_BAUDRATE, SERIAL_8N1, DXL_RX_PIN, DXL_TX_PIN);
  delay(500);

  Serial.println("Starting direct AX-12A UART driver (Protocol 1.0)...");

  for (uint8_t i = 0; i < NUM_DXL_JOINTS; ++i) {
    const uint8_t id = DXL_IDS[i];

    // AX-12A defaults to joint mode. Do not call Protocol 2.0 operating-mode
    // functions; configure torque and speed using Protocol 1.0 registers.
    if (!setSpeed(id, DEFAULT_DXL_SPEED)) {
      Serial.printf("Dynamixel %u: could not set speed\n", id);
    }

    // Disable torque last: the speed write can leave it switched on.
    if (!setTorque(id, false)) {
      Serial.printf("Dynamixel %u: could not disable torque during startup\n", id);
    } else {
      Serial.printf("Dynamixel %u: torque disable command sent\n", id);
    }

    uint8_t value = 0;
    if (readByte(id, REG_TORQUE_ENABLE, value)) {
      Serial.printf("Dynamixel %u: torque register = %u\n", id, value);
    }
  }

  // Gripper: start PWM and hold the open position straight away,
  // so the servo is being driven before any ROS command arrives.
  gripperInitPwm();
  servo_deg_ = GRIPPER_OPEN_DEG;
  gripperWriteAngle(servo_deg_);
  gripper_active_ = true;

  Serial.println("Arm driver initialization complete.");
}

// Reads one byte from a servo's control table (Protocol 1.0 READ).
bool ArmDriver::readByte(uint8_t id, uint8_t address, uint8_t &value) {
  uint8_t request[8] = {0xFF, 0xFF, id, 0x04, 0x02, address, 0x01, 0x00};
  request[7] = static_cast<uint8_t>(~(id + 0x04 + 0x02 + address + 0x01));
  uint8_t reply[7];  // FF FF ID LEN ERR VALUE CHK
  if (!transact(request, sizeof(request), reply, sizeof(reply))) return false;
  value = reply[5];
  return true;
}

// Sends the torque command to every servo, then READS BACK each servo's
// Torque Enable register to check it really changed, retrying up to 3
// times. Returns true only if every servo reads back the wanted state.
bool ArmDriver::setTorqueAll(bool on) {
  // Set this first: from now on no goal position is written while
  // disabling (a goal write switches AX-12A torque back on).
  torque_enabled_ = on;

  bool confirmed = true;
  size_t pos = 0;
  torque_report_[0] = '\0';

  for (uint8_t i = 0; i < NUM_DXL_JOINTS; ++i) {
    const uint8_t id = DXL_IDS[i];

    if (on) {
      // Speed is set again on every enable and checked: Moving Speed 0
      // means FULL speed on the AX-12A, so a servo that missed the
      // start-up write would race to its goal and overload.
      bool speedOk = false;
      for (int attempt = 1; attempt <= 3 && !speedOk; ++attempt) {
        setSpeed(id, DEFAULT_DXL_SPEED);
        uint8_t lo = 0, hi = 0;
        speedOk = readByte(id, REG_MOVING_SPEED, lo) &&
                  readByte(id, REG_MOVING_SPEED + 1, hi) &&
                  (static_cast<uint16_t>(lo) | (hi << 8)) == DEFAULT_DXL_SPEED;
      }
      if (!speedOk) {
        Serial.printf("Dynamixel %u: speed NOT confirmed, keeping torque off\n",
                      id);
        confirmed = false;
        pos += snprintf(torque_report_ + pos, sizeof(torque_report_) - pos,
                        "%u:noSpeed ", id);
        if (pos >= sizeof(torque_report_)) pos = sizeof(torque_report_) - 1;
        setTorque(id, false);
        continue;  // never enable a servo that might run at full speed
      }

      // An overload shutdown sets Torque Limit to 0; restore it to the
      // configured value so the servo can drive again.
      const uint8_t limit[2] = {
        static_cast<uint8_t>(DXL_TORQUE_LIMIT & 0xFF),
        static_cast<uint8_t>(DXL_TORQUE_LIMIT >> 8)
      };
      uint8_t limitErr = 0;
      writeRegister(id, REG_TORQUE_LIMIT, limit, 2, limitErr);
    }

    // If the position can be read, make it the goal before enabling,
    // so the joint holds where it is.
    if (on) {
      uint16_t raw = 0;
      uint8_t error = 0;
      if (readDxlPosition(id, raw, error) && error == 0) {
        const uint8_t data[2] = {
          static_cast<uint8_t>(raw & 0xFF),
          static_cast<uint8_t>(raw >> 8)
        };
        writeRegister(id, REG_GOAL_POSITION, data, 2, error);
      }
    }

    // Write, then read back; retry if the register did not change.
    const char *state = "?";
    bool ok = false;
    for (int attempt = 1; attempt <= 3 && !ok; ++attempt) {
      setTorque(id, on);
      uint8_t value = 0xFF;
      if (readByte(id, REG_TORQUE_ENABLE, value)) {
        state = value ? "ON" : "off";
        ok = (value != 0) == on;
      }
      if (!ok) {
        Serial.printf("Dynamixel %u: torque %s attempt %d failed (reads %s)\n",
                      id, on ? "on" : "off", attempt, state);
        delay(5);
      }
    }
    if (!ok) confirmed = false;

    pos += snprintf(torque_report_ + pos, sizeof(torque_report_) - pos,
                    "%u:%s ", id, state);
    if (pos >= sizeof(torque_report_)) pos = sizeof(torque_report_) - 1;
  }

  // Torque off also releases the gripper (duty 0 = no pulses) so the whole
  // arm goes limp. Torque on re-sends the last commanded gripper angle.
  if (on) {
    gripperWriteAngle(servo_deg_);
    gripper_active_ = true;
  } else {
    gripperWriteDuty(0);
    gripper_active_ = false;
  }

  Serial.printf("Torque %s (%s): %s\n", on ? "ON" : "OFF",
                confirmed ? "confirmed" : "NOT confirmed", torque_report_);
  return confirmed;
}

// ---- Gripper PWM, raw LEDC (works on Arduino-ESP32 core 2.x and 3.x) ----

void ArmDriver::gripperInitPwm() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(SERVO_PIN, GRIPPER_PWM_FREQ_HZ, GRIPPER_PWM_RES_BITS);
#else
  ledcSetup(GRIPPER_LEDC_CHANNEL, GRIPPER_PWM_FREQ_HZ, GRIPPER_PWM_RES_BITS);
  ledcAttachPin(SERVO_PIN, GRIPPER_LEDC_CHANNEL);
#endif
}

void ArmDriver::gripperWriteDuty(uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(GRIPPER_LEDC_CHANNEL, duty);
#endif
}

// Angle (0-180 deg) -> pulse width (SERVO_MIN_US..SERVO_MAX_US) -> LEDC duty.
void ArmDriver::gripperWriteAngle(float degrees) {
  degrees = constrain(degrees, 0.0f, 180.0f);
  const float pulseUs = SERVO_MIN_US +
      (degrees / 180.0f) * static_cast<float>(SERVO_MAX_US - SERVO_MIN_US);
  const float periodUs = 1000000.0f / static_cast<float>(GRIPPER_PWM_FREQ_HZ);
  const uint32_t maxDuty = (1UL << GRIPPER_PWM_RES_BITS) - 1;
  gripperWriteDuty(static_cast<uint32_t>(
      lroundf((pulseUs / periodUs) * static_cast<float>(maxDuty))));
}

void ArmDriver::setGripper(float degrees) {
  servo_deg_ = constrain(degrees, 0.0f, 180.0f);
  gripperWriteAngle(servo_deg_);
  gripper_active_ = true;
  Serial.printf("Gripper: %.1f deg\n", servo_deg_);
}

void ArmDriver::setGoal(uint8_t joint, float degrees) {
  // The gripper is a plain PWM servo, independent of Dynamixel torque.
  if (joint == SERVO_JOINT) {
    setGripper(degrees);
    return;
  }

  // Writing a goal position turns AX-12A torque on, so ignore commands
  // while torque is disabled.
  if (!torque_enabled_) {
    Serial.printf("Joint %u: ignored, torque is off\n", joint);
    return;
  }
  Serial.printf("Joint %u: goal %.1f deg\n", joint, degrees);

  if (joint >= NUM_DXL_JOINTS) return;

  // Commands are relative to the joint's zero offset; clamp in the
  // hardware frame so the AX-12A's 0-300 deg limit still applies.
  const float hw_deg = constrain(degrees + DXL_ZERO_OFFSET_DEG[joint],
                                 0.0f, 300.0f);
  const uint16_t goal = static_cast<uint16_t>(
      (hw_deg * 1023.0f / 300.0f) + 0.5f);

  const uint8_t data[2] = {
    static_cast<uint8_t>(goal & 0xFF),
    static_cast<uint8_t>(goal >> 8)
  };

  uint8_t error = 0;
  if (writeRegister(DXL_IDS[joint], REG_GOAL_POSITION, data, 2, error) &&
      error == 0) {
    Serial.printf("Dynamixel %u: goal %u accepted\n", DXL_IDS[joint], goal);
    last_dxl_position_[joint] = goal;
  }
}

float ArmDriver::readPosition(uint8_t joint) {
  if (joint == SERVO_JOINT) {
    // The 9g PWM servo has no position feedback; report its last command.
    return servo_deg_;
  }

  if (joint >= NUM_DXL_JOINTS) return 0.0f;

  uint16_t rawPosition = 0;
  uint8_t error = 0;

  if (readDxlPosition(DXL_IDS[joint], rawPosition, error)) {
    last_dxl_position_[joint] = rawPosition;
  }

  // Return the last valid reading if a poll times out.
  return last_dxl_position_[joint] * (300.0f / 1023.0f)
         - DXL_ZERO_OFFSET_DEG[joint];
}