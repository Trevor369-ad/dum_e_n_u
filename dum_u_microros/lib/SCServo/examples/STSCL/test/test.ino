#include <SMS_STS.h>

SMS_STS sms_sts;

#define S_RXD 18
#define S_TXD 19

int SERVO_ID = 1;

void setup()
{
  Serial.begin(115200);

  Serial1.begin(1000000, SERIAL_8N1, S_RXD, S_TXD);
  sms_sts.pSerial = &Serial1;

  delay(1000);
}

void loop()
{
  sms_sts.WritePosEx(SERVO_ID, 0, 500, 50);
  Serial.println("Till 0");
  delay(10000);

  sms_sts.WritePosEx(SERVO_ID, 4095, 500, 50);
  Serial.println("Till 4095");
  delay(10000);
}