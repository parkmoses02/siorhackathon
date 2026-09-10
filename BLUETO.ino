#include <Wire.h>
#include <SoftwareSerial.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm(0x41);

// SoftwareSerial(rxPin, txPin)
// ZS-040 TXD -> Arduino D2
// Arduino D3 -> voltage divider -> ZS-040 RXD
SoftwareSerial bluetooth(2, 3);

const uint8_t CHANNEL_BASE       = 9;
const uint8_t CHANNEL_GRIPPER    = 10;
const uint8_t CHANNEL_WRIST      = 11;
const uint8_t CHANNEL_ELBOW      = 13;
const uint8_t CHANNEL_SHOULDER_A = 14;
const uint8_t CHANNEL_SHOULDER_B = 15;

const int SERVO_MIN = 123;
const int SERVO_MAX = 492;

// CH9: 360-degree position servo
int baseAngle = 180;
const int BASE_MIN  = 0;
const int BASE_MAX  = 360;
const int BASE_STEP = 30;

// CH10: 180-degree position servo
int gripperAngle = 70;
const int GRIPPER_MIN  = 30;
const int GRIPPER_MAX  = 110;
const int GRIPPER_STEP = 20;

// CH11: 180-degree position servo
int wristAngle = 30;
const int WRIST_MIN  = 0;
const int WRIST_MAX  = 180;
const int WRIST_STEP = 20;

// CH13: continuous-rotation servo
const int ELBOW_STOP    = 90;
const int ELBOW_SUPPORT = 85;
const int ELBOW_TO_ZERO = 60;
const int ELBOW_TO_180  = 100;

// CH14/15: inward-facing continuous-rotation servos
const int SHOULDER_STOP = 90;
const int SHOULDER_UP_CH14 = 120;
const int SHOULDER_UP_CH15 = 120;
const int SHOULDER_DOWN_CH14 = 75;
const int SHOULDER_DOWN_CH15 = 75;

const unsigned long CONTINUOUS_MOVE_MS = 200;
const unsigned long POSITION_MOVE_MS   = 250;

int value180ToPulse(int value)
{
  value = constrain(value, 0, 180);
  return map(value, 0, 180, SERVO_MIN, SERVO_MAX);
}

int angle360ToPulse(int angle)
{
  angle = constrain(angle, 0, 360);
  return map(angle, 0, 360, SERVO_MIN, SERVO_MAX);
}

void setServo180(uint8_t channel, int value)
{
  pwm.setPWM(channel, 0, value180ToPulse(value));
}

void setServo360Position(uint8_t channel, int angle)
{
  pwm.setPWM(channel, 0, angle360ToPulse(angle));
}

void sendLine(const __FlashStringHelper* message)
{
  Serial.println(message);
  bluetooth.println(message);
}

void reportAngle(const __FlashStringHelper* name, int angle)
{
  Serial.print(name);
  Serial.print(angle);
  Serial.println(F(" deg"));

  bluetooth.print(name);
  bluetooth.print(angle);
  bluetooth.println(F(" deg"));
}

void stopElbow()
{
  setServo180(CHANNEL_ELBOW, ELBOW_STOP);
}

void supportElbow()
{
  setServo180(CHANNEL_ELBOW, ELBOW_SUPPORT);
}

void moveElbowToZero()
{
  setServo180(CHANNEL_ELBOW, ELBOW_TO_ZERO);
  delay(CONTINUOUS_MOVE_MS);
  stopElbow();
}

void moveElbowTo180()
{
  setServo180(CHANNEL_ELBOW, ELBOW_TO_180);
  delay(CONTINUOUS_MOVE_MS);
  stopElbow();
}

void moveBase(int change)
{
  int target = constrain(baseAngle + change, BASE_MIN, BASE_MAX);

  if (target == baseAngle) {
    sendLine(F("CH9 limit"));
    return;
  }

  supportElbow();
  baseAngle = target;
  setServo360Position(CHANNEL_BASE, baseAngle);
  delay(POSITION_MOVE_MS);
  stopElbow();

  reportAngle(F("CH9: "), baseAngle);
}

void moveGripper(int change)
{
  int target = constrain(
    gripperAngle + change,
    GRIPPER_MIN,
    GRIPPER_MAX
  );

  if (target == gripperAngle) {
    sendLine(F("CH10 limit"));
    return;
  }

  supportElbow();
  gripperAngle = target;
  setServo180(CHANNEL_GRIPPER, gripperAngle);
  delay(POSITION_MOVE_MS);
  stopElbow();

  reportAngle(F("CH10: "), gripperAngle);
}

void moveWrist(int change)
{
  int target = constrain(wristAngle + change, WRIST_MIN, WRIST_MAX);

  if (target == wristAngle) {
    sendLine(F("CH12 limit"));
    return;
  }

  supportElbow();
  wristAngle = target;
  setServo180(CHANNEL_WRIST, wristAngle);
  delay(POSITION_MOVE_MS);
  stopElbow();

  reportAngle(F("CH11: "), wristAngle);
}

void stopShoulder()
{
  setServo180(CHANNEL_SHOULDER_A, SHOULDER_STOP);
  setServo180(CHANNEL_SHOULDER_B, SHOULDER_STOP);
}

void moveShoulderUp()
{
  supportElbow();
  setServo180(CHANNEL_SHOULDER_A, SHOULDER_UP_CH14);
  setServo180(CHANNEL_SHOULDER_B, SHOULDER_UP_CH15);
  delay(CONTINUOUS_MOVE_MS);
  stopShoulder();
  stopElbow();
  sendLine(F("CH14/15 up"));
}

void moveShoulderDown()
{
  supportElbow();
  setServo180(CHANNEL_SHOULDER_A, SHOULDER_DOWN_CH14);
  setServo180(CHANNEL_SHOULDER_B, SHOULDER_DOWN_CH15);
  delay(CONTINUOUS_MOVE_MS);
  stopShoulder();
  stopElbow();
  sendLine(F("CH14/15 down"));
}

void emergencyStop()
{
  stopElbow();
  stopShoulder();
  sendLine(F("Emergency stop"));
}

void printHelp()
{
  sendLine(F("=== Robot arm Bluetooth control ==="));
  sendLine(F("T/G: CH9 -/+"));
  sendLine(F("Y/H: CH10 -/+"));
  sendLine(F("Z/X: CH11 -/+"));
  sendLine(F("U/J: CH13 up/down"));
  sendLine(F("I/K: CH14/15 up/down"));
  sendLine(F("W/A/S/D and Space: drive only (ignored)"));
  sendLine(F("?: show help"));
}

void handleCommand(char command)
{
  if (command >= 'a' && command <= 'z') {
    command = command - 'a' + 'A';
  }

  if (command == '\r' || command == '\n') {
    return;
  }

  switch (command) {
    // CH9: -/+
    case 'T': moveBase(-BASE_STEP); break;
    case 'G': moveBase(BASE_STEP);  break;

    // CH10: -/+
    case 'H': moveGripper(GRIPPER_STEP);  break;
    case 'Y': moveGripper(-GRIPPER_STEP); break;

    // CH11: -/+
    case 'X': moveWrist(WRIST_STEP);  break;
    case 'Z': moveWrist(-WRIST_STEP); break;

    // CH13: up/down
    case 'U': moveElbowTo180(); break;
    case 'J': moveElbowToZero(); break;

    // CH14/15: up/down
    case 'I': moveShoulderUp();   break;
    case 'K': moveShoulderDown(); break;

    // These commands belong exclusively to the drive Arduino.
    // They must not move the robot arm or produce an error response.
    case 'W':
    case 'A':
    case 'S':
    case 'D':
    case ' ':
      break;

    case '?':
      printHelp();
      break;

    default:
      sendLine(F("Unknown command"));
      break;
  }
}

void setup()
{
  Serial.begin(9600);
  bluetooth.begin(9600);
  Wire.begin();

  if (!pwm.begin()) {
    sendLine(F("PCA9685 connection failed"));
    while (true) {
      delay(100);
    }
  }

  pwm.setPWMFreq(50);
  delay(100);

  stopElbow();
  stopShoulder();

  supportElbow();
  setServo360Position(CHANNEL_BASE, baseAngle);
  delay(POSITION_MOVE_MS);
  setServo180(CHANNEL_GRIPPER, gripperAngle);
  delay(POSITION_MOVE_MS);
  setServo180(CHANNEL_WRIST, wristAngle);
  delay(POSITION_MOVE_MS);
  stopElbow();

  printHelp();
}

void loop()
{
  // Existing USB serial control remains available.
  while (Serial.available() > 0) {
    handleCommand(Serial.read());
  }

  // Wireless commands from ZS-040 use the same key map.
  while (bluetooth.available() > 0) {
    handleCommand(bluetooth.read());
  }
}
