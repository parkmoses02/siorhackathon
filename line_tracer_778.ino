#include <Servo.h>
#include <SoftwareSerial.h>

// ================================================================
// 핀 설정
// ================================================================

const int PIN_SERVO_STEER = 9;

// L298N 왼쪽 모터
const int PIN_MOTOR_L_PWM = 5;
const int PIN_MOTOR_L_IN1 = 6;
const int PIN_MOTOR_L_IN2 = 7;

// L298N 오른쪽 모터
const int PIN_MOTOR_R_PWM = 3;
const int PIN_MOTOR_R_IN1 = 4;
const int PIN_MOTOR_R_IN2 = 8;

// 블루투스: Arduino 기준 RX, TX
const int PIN_BLUETOOTH_RX = 2;
const int PIN_BLUETOOTH_TX = 10;

SoftwareSerial bluetoothSerial(
  PIN_BLUETOOTH_RX,
  PIN_BLUETOOTH_TX
);

Servo steerServo;

// ================================================================
// 튜닝값
// ================================================================

const long BLUETOOTH_BAUD_RATE = 9600;

const int MANUAL_SPEED = 150;

// 좌우 모터 출력 보정
const int MOTOR_LEFT_TRIM = 0;
const int MOTOR_RIGHT_TRIM = 0;

// 서보 조향 범위
const int SERVO_CENTER_ANGLE = 105;
const int SERVO_MAX_LEFT_ANGLE = 60;
const int SERVO_MAX_RIGHT_ANGLE = 150;

// A 또는 D를 한 번 누를 때 움직이는 각도
const int STEERING_STEP = 20;

// 최대 조향에서 안쪽 바퀴의 최대 감속량
const int MANUAL_DIFFERENTIAL_REDUCTION = 70;

// Space 중복 입력 방지
const unsigned long SPACE_TOGGLE_DEBOUNCE_MS = 250;

// 현재 조향각
int steeringAngle = SERVO_CENTER_ANGLE;

// 1: 전진, -1: 후진, 0: 정지
int driveDirection = 0;

bool paused = false;
bool spaceToggleInitialized = false;

unsigned long lastSpaceToggleTime = 0;

// ================================================================
// 모터 출력 보정
// ================================================================

int applyMotorTrim(int signedSpeed, int trim) {
  if (signedSpeed == 0) {
    return 0;
  }

  int magnitude = constrain(
    abs(signedSpeed) + trim,
    0,
    255
  );

  if (signedSpeed > 0) {
    return magnitude;
  }

  return -magnitude;
}

// ================================================================
// 왼쪽 모터
// ================================================================

void writeLeftMotor(int signedSpeed) {
  signedSpeed = constrain(
    signedSpeed,
    -255,
    255
  );

  if (signedSpeed > 0) {
    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, HIGH);
    analogWrite(PIN_MOTOR_L_PWM, signedSpeed);
  }
  else if (signedSpeed < 0) {
    digitalWrite(PIN_MOTOR_L_IN1, HIGH);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);
    analogWrite(PIN_MOTOR_L_PWM, -signedSpeed);
  }
  else {
    analogWrite(PIN_MOTOR_L_PWM, 0);

    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);
  }
}

// ================================================================
// 오른쪽 모터
// ================================================================

void writeRightMotor(int signedSpeed) {
  signedSpeed = constrain(
    signedSpeed,
    -255,
    255
  );

  if (signedSpeed > 0) {
    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, HIGH);
    analogWrite(PIN_MOTOR_R_PWM, signedSpeed);
  }
  else if (signedSpeed < 0) {
    digitalWrite(PIN_MOTOR_R_IN1, HIGH);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);
    analogWrite(PIN_MOTOR_R_PWM, -signedSpeed);
  }
  else {
    analogWrite(PIN_MOTOR_R_PWM, 0);

    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);
  }
}

void driveMotors(int leftSpeed, int rightSpeed) {
  leftSpeed = applyMotorTrim(
    leftSpeed,
    MOTOR_LEFT_TRIM
  );

  rightSpeed = applyMotorTrim(
    rightSpeed,
    MOTOR_RIGHT_TRIM
  );

  writeLeftMotor(leftSpeed);
  writeRightMotor(rightSpeed);
}

void stopMotor() {
  writeLeftMotor(0);
  writeRightMotor(0);
}

// ================================================================
// 서보 조향
// ================================================================

void setSteering(int requestedAngle) {
  steeringAngle = constrain(
    requestedAngle,
    SERVO_MAX_LEFT_ANGLE,
    SERVO_MAX_RIGHT_ANGLE
  );

  steerServo.write(steeringAngle);
}

// ================================================================
// 차동 주행
// ================================================================

void applyDrive() {
  if (driveDirection == 0 || paused) {
    stopMotor();
    return;
  }

  int leftSpeed = MANUAL_SPEED;
  int rightSpeed = MANUAL_SPEED;

  int innerWheelSpeed = constrain(
    MANUAL_SPEED -
      MANUAL_DIFFERENTIAL_REDUCTION,
    0,
    255
  );

  if (steeringAngle < SERVO_CENTER_ANGLE) {
    // 좌회전: 왼쪽 바퀴 감속
    leftSpeed = innerWheelSpeed;
  }
  else if (steeringAngle > SERVO_CENTER_ANGLE) {
    // 우회전: 오른쪽 바퀴 감속
    rightSpeed = innerWheelSpeed;
  }

  if (driveDirection < 0) {
    leftSpeed = -leftSpeed;
    rightSpeed = -rightSpeed;
  }

  driveMotors(
    leftSpeed,
    rightSpeed
  );
}

// ================================================================
// Space 정지/재출발
// ================================================================

void togglePause() {
  unsigned long now = millis();

  if (
    spaceToggleInitialized &&
    now - lastSpaceToggleTime <
      SPACE_TOGGLE_DEBOUNCE_MS
  ) {
    return;
  }

  spaceToggleInitialized = true;
  lastSpaceToggleTime = now;

  paused = !paused;

  if (paused) {
    stopMotor();
    bluetoothSerial.println("STOP");
  }
  else {
    bluetoothSerial.println("RUN");
  }
}

// ================================================================
// 블루투스 명령
// ================================================================

void processBluetoothCommands() {
  while (bluetoothSerial.available() > 0) {
    char command = bluetoothSerial.read();

    if (command >= 'A' && command <= 'Z') {
      command = command - 'A' + 'a';
    }

    switch (command) {
      case 'w':
        // 조향각은 유지하고 전진
        driveDirection = 1;
        bluetoothSerial.println("FORWARD");
        break;

      case 's':
        // 조향각은 유지하고 후진
        driveDirection = -1;
        bluetoothSerial.println("REVERSE");
        break;

      case 'a':
        setSteering(steeringAngle - STEERING_STEP);

        // 정지 상태라면 기존 코드처럼 전진 회전 시작
        if (driveDirection == 0) {
          driveDirection = 1;
        }

        bluetoothSerial.print("STEERING: ");
        bluetoothSerial.println(steeringAngle);
        break;

      case 'd':
        setSteering(steeringAngle + STEERING_STEP);

        // 정지 상태라면 기존 코드처럼 전진 회전 시작
        if (driveDirection == 0) {
          driveDirection = 1;
        }

        bluetoothSerial.print("STEERING: ");
        bluetoothSerial.println(steeringAngle);
        break;

      case ' ':
        togglePause();
        break;

      case '\r':
      case '\n':
        break;
    }
  }
}

// ================================================================
// setup
// ================================================================

void setup() {
  pinMode(PIN_MOTOR_L_PWM, OUTPUT);
  pinMode(PIN_MOTOR_L_IN1, OUTPUT);
  pinMode(PIN_MOTOR_L_IN2, OUTPUT);

  pinMode(PIN_MOTOR_R_PWM, OUTPUT);
  pinMode(PIN_MOTOR_R_IN1, OUTPUT);
  pinMode(PIN_MOTOR_R_IN2, OUTPUT);

  stopMotor();

  steerServo.attach(PIN_SERVO_STEER);
  setSteering(SERVO_CENTER_ANGLE);

  bluetoothSerial.begin(
    BLUETOOTH_BAUD_RATE
  );

  bluetoothSerial.println("CHASSIS READY");
}

// ================================================================
// loop
// ================================================================

void loop() {
  processBluetoothCommands();
  applyDrive();
}