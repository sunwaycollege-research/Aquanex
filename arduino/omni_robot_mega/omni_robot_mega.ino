#include <AccelStepper.h>

// Arduino Mega 2560 + four DM542 drivers.
// STEP/DIR pins retained from the user's working robot configuration.
const byte M1_STEP = 2, M1_DIR = 22; // Front Right
const byte M2_STEP = 3, M2_DIR = 24; // Front Left
const byte M3_STEP = 4, M3_DIR = 26; // Back Left
const byte M4_STEP = 5, M4_DIR = 28; // Back Right

const int M1_FORWARD = 1;
const int M2_FORWARD = -1;
const int M3_FORWARD = -1;
const int M4_FORWARD = 1;

const byte FRONT_ECHO = 8, FRONT_TRIG = 9;
const byte RIGHT_ECHO = 6, RIGHT_TRIG = 7;
const byte LEFT_ECHO = 10, LEFT_TRIG = 11;
const byte BACK_ECHO = 12, BACK_TRIG = 13;

const float OBSTACLE_CM = 10.0;
const float MAX_SPEED = 150.0;
const float ACCELERATION = 100.0;
const long MOVE_DISTANCE = 1000000L;

AccelStepper motor1(AccelStepper::DRIVER, M1_STEP, M1_DIR);
AccelStepper motor2(AccelStepper::DRIVER, M2_STEP, M2_DIR);
AccelStepper motor3(AccelStepper::DRIVER, M3_STEP, M3_DIR);
AccelStepper motor4(AccelStepper::DRIVER, M4_STEP, M4_DIR);

// Ultrasonic states and fault sentinel values:
// -2.0 = uninitialized, echo never rose (fault/unplugged), or stuck HIGH
// -1.0 = clean trigger + echo rose, no echo returned within timeout (clear / >3m)
const float SENSOR_FAULT_CM = -2.0f;
const float SENSOR_NO_ECHO_CM = -1.0f;
const unsigned long ECHO_WAIT_HIGH_US = 2500UL;
const unsigned long ECHO_TIMEOUT_US = 18000UL;
const unsigned long SENSOR_INTERVAL_MS = 28UL;
const unsigned long TELEMETRY_INTERVAL_MS = 150UL;
const unsigned long COMMAND_TIMEOUT_MS = 1500UL;

enum UltrasonicState { US_IDLE, US_WAIT_HIGH, US_WAIT_LOW };

float frontCm = SENSOR_FAULT_CM, rightCm = SENSOR_FAULT_CM, backCm = SENSOR_FAULT_CM, leftCm = SENSOR_FAULT_CM;
const byte trigPins[4] = { FRONT_TRIG, RIGHT_TRIG, BACK_TRIG, LEFT_TRIG };
const byte echoPins[4] = { FRONT_ECHO, RIGHT_ECHO, BACK_ECHO, LEFT_ECHO };
float *sensorValues[4] = { &frontCm, &rightCm, &backCm, &leftCm };
byte sensorIndex = 0;
UltrasonicState usState = US_IDLE;
unsigned long lastSensorPoll = 0, lastTelemetry = 0, lastCommandAt = 0;
unsigned long trigSentMicros = 0, echoStartMicros = 0;
char movement = 'X';
String inputLine;

char telemetryBuf[128];
byte telemetryLen = 0;
byte telemetryPos = 0;

void setMotor(AccelStepper &m, int direction) {
  if (direction == 0) { m.stop(); return; }
  long target = m.currentPosition() + (long)direction * MOVE_DISTANCE;
  m.moveTo(target);
}

void moveRobot(int a, int b, int c, int d) {
  setMotor(motor1, a); setMotor(motor2, b);
  setMotor(motor3, c); setMotor(motor4, d);
}

void stopRobot() {
  movement = 'X';
  motor1.stop(); motor2.stop(); motor3.stop(); motor4.stop();
}

// Fault/uninitialized (-2.0) and close/zero readings (0 <= cm < OBSTACLE_CM) fail closed.
// Clean out-of-range timeouts (-1.0) are treated as clear.
bool sensorBlocked(float cm) {
  return cm <= -1.5f || (cm >= 0.0f && cm < OBSTACLE_CM);
}

bool commandBlocked(char cmd) {
  switch (cmd) {
    case 'W': return sensorBlocked(frontCm);
    case 'S': return sensorBlocked(backCm);
    case 'A': return sensorBlocked(leftCm);
    case 'D': return sensorBlocked(rightCm);
    case 'Q': return sensorBlocked(frontCm) || sensorBlocked(leftCm);
    case 'E': return sensorBlocked(frontCm) || sensorBlocked(rightCm);
    case 'Z': return sensorBlocked(backCm) || sensorBlocked(leftCm);
    case 'C': return sensorBlocked(backCm) || sensorBlocked(rightCm);
    default: return false;
  }
}

void executeCommand(char cmd) {
  if (cmd == 'X') {
    stopRobot();
    lastCommandAt = millis();
    return;
  }
  if (String("WSADQEZC").indexOf(cmd) < 0) return;
  lastCommandAt = millis();
  if (commandBlocked(cmd)) { stopRobot(); return; }
  // Avoid resetting AccelStepper targets on keepalive repeats of the same direction.
  if (movement == cmd) return;
  switch (cmd) {
    case 'W': moveRobot(M1_FORWARD, M2_FORWARD, M3_FORWARD, M4_FORWARD); break;
    case 'S': moveRobot(-M1_FORWARD, -M2_FORWARD, -M3_FORWARD, -M4_FORWARD); break;
    case 'A': moveRobot(M1_FORWARD, -M2_FORWARD, M3_FORWARD, -M4_FORWARD); break;
    case 'D': moveRobot(-M1_FORWARD, M2_FORWARD, -M3_FORWARD, M4_FORWARD); break;
    case 'Q': moveRobot(M1_FORWARD, 0, M3_FORWARD, 0); break;
    case 'E': moveRobot(0, M2_FORWARD, 0, M4_FORWARD); break;
    case 'Z': moveRobot(0, -M2_FORWARD, 0, -M4_FORWARD); break;
    case 'C': moveRobot(-M1_FORWARD, 0, -M3_FORWARD, 0); break;
  }
  movement = cmd;
}

void finishSensorPoll(float valueCm) {
  *sensorValues[sensorIndex] = valueCm;
  sensorIndex = (sensorIndex + 1) % 4;
  lastSensorPoll = millis();
  usState = US_IDLE;
}

// Non-blocking ultrasonic state machine so motor.run() is never starved by pulseIn().
void pollOneUltrasonic() {
  unsigned long nowMs = millis();
  unsigned long nowUs = micros();

  if (usState == US_IDLE) {
    if (nowMs - lastSensorPoll < SENSOR_INTERVAL_MS) return;
    byte echoPin = echoPins[sensorIndex];
    if (digitalRead(echoPin) == HIGH) {
      finishSensorPoll(SENSOR_FAULT_CM);
      return;
    }
    byte trigPin = trigPins[sensorIndex];
    digitalWrite(trigPin, LOW); delayMicroseconds(2);
    digitalWrite(trigPin, HIGH); delayMicroseconds(10);
    digitalWrite(trigPin, LOW);
    trigSentMicros = micros();
    usState = US_WAIT_HIGH;
    return;
  }

  byte echoPin = echoPins[sensorIndex];
  if (usState == US_WAIT_HIGH) {
    if (digitalRead(echoPin) == HIGH) {
      echoStartMicros = nowUs;
      usState = US_WAIT_LOW;
      return;
    }
    if (nowUs - trigSentMicros > ECHO_WAIT_HIGH_US) {
      finishSensorPoll(SENSOR_FAULT_CM);
    }
    return;
  }

  if (usState == US_WAIT_LOW) {
    if (digitalRead(echoPin) == LOW) {
      unsigned long duration = nowUs - echoStartMicros;
      finishSensorPoll((duration * 0.0343f) / 2.0f);
      return;
    }
    if (nowUs - echoStartMicros > ECHO_TIMEOUT_US) {
      finishSensorPoll(SENSOR_NO_ECHO_CM);
    }
  }
}

void queueTelemetry() {
  if (telemetryLen > 0) return;
  if (millis() - lastTelemetry < TELEMETRY_INTERVAL_MS) return;
  lastTelemetry = millis();

  bool obstacle = sensorBlocked(frontCm) || sensorBlocked(rightCm) || sensorBlocked(backCm) || sensorBlocked(leftCm);
  char fBuf[10], rBuf[10], bBuf[10], lBuf[10];
  dtostrf(frontCm, 1, 1, fBuf);
  dtostrf(rightCm, 1, 1, rBuf);
  dtostrf(backCm, 1, 1, bBuf);
  dtostrf(leftCm, 1, 1, lBuf);

  char moveStr[5];
  if (movement == 'X') {
    strcpy(moveStr, "STOP");
  } else {
    moveStr[0] = movement;
    moveStr[1] = '\0';
  }

  int written = snprintf(
    telemetryBuf,
    sizeof(telemetryBuf),
    "{\"front\":%s,\"right\":%s,\"back\":%s,\"left\":%s,\"movement\":\"%s\",\"obstacle\":%s}\n",
    fBuf, rBuf, bBuf, lBuf, moveStr, obstacle ? "true" : "false"
  );
  if (written > 0 && written < (int)sizeof(telemetryBuf)) {
    telemetryLen = (byte)written;
    telemetryPos = 0;
  }
}

// Drain telemetry without ever blocking Serial.print at 9600 baud.
void flushTelemetry() {
  while (telemetryPos < telemetryLen && Serial.availableForWrite() > 0) {
    Serial.write((uint8_t)telemetryBuf[telemetryPos++]);
  }
  if (telemetryPos >= telemetryLen) {
    telemetryPos = 0;
    telemetryLen = 0;
  }
}

void setup() {
  Serial.begin(9600);
  pinMode(FRONT_TRIG, OUTPUT); pinMode(FRONT_ECHO, INPUT);
  pinMode(RIGHT_TRIG, OUTPUT); pinMode(RIGHT_ECHO, INPUT);
  pinMode(LEFT_TRIG, OUTPUT); pinMode(LEFT_ECHO, INPUT);
  pinMode(BACK_TRIG, OUTPUT); pinMode(BACK_ECHO, INPUT);
  digitalWrite(FRONT_TRIG, LOW); digitalWrite(RIGHT_TRIG, LOW);
  digitalWrite(LEFT_TRIG, LOW); digitalWrite(BACK_TRIG, LOW);
  AccelStepper *motors[] = { &motor1, &motor2, &motor3, &motor4 };
  for (byte i = 0; i < 4; i++) {
    motors[i]->setMaxSpeed(MAX_SPEED);
    motors[i]->setAcceleration(ACCELERATION);
    motors[i]->setCurrentPosition(0);
  }
  inputLine.reserve(12);
  lastCommandAt = millis();
  Serial.println("OMNI_ROBOT_READY");
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (inputLine.length() > 0) {
        inputLine.trim();
        if (inputLine.length() > 0) executeCommand(toupper(inputLine.charAt(0)));
        inputLine = "";
      }
    } else if (inputLine.length() < 12) inputLine += ch;
  }

  pollOneUltrasonic();
  // Independent firmware safety layers:
  // 1. Stop if an obstacle or sensor fault appears in the current travel direction.
  // 2. Stop if no command/keepalive arrives within COMMAND_TIMEOUT_MS.
  if (movement != 'X' && (commandBlocked(movement) || (millis() - lastCommandAt > COMMAND_TIMEOUT_MS))) {
    stopRobot();
  }

  motor1.run(); motor2.run(); motor3.run(); motor4.run();
  queueTelemetry();
  flushTelemetry();
}
