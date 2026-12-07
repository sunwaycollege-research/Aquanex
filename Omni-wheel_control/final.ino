
// Four-wheel Omni Robot Control
// Arduino Uno + 4 DM542 Drivers

// STEP pins (PUL-)
const int stepPins[4] = {7, 8, 3, 5};

// DIR pins (DIR-)
const int dirPins[4] = {6, 9, 4, 10};

// Very low speed
const int stepDelay = 5000;  // Microseconds
const int pulseWidth = 5;

// Direction patterns for each wheel
// Order: Front Right, Front Left, Back Left, Back Right

// Adjust these patterns if your wheel mounting orientation differs.
const int forwardDir[4] = {HIGH, HIGH, HIGH, HIGH};
const int backwardDir[4] = {LOW, LOW, LOW, LOW};

const int leftDir[4] = {LOW, HIGH, LOW, HIGH};
const int rightDir[4] = {HIGH, LOW, HIGH, LOW};

bool moving = false;
int currentDirection[4] = {0, 0, 0, 0};

void setup() {
  Serial.begin(9600);

  for (int i = 0; i < 4; i++) {
    pinMode(stepPins[i], OUTPUT);
    pinMode(dirPins[i], OUTPUT);

    digitalWrite(stepPins[i], LOW);
    digitalWrite(dirPins[i], LOW);
  }

  Serial.println("Omni Robot Ready!");
  Serial.println("W = Forward");
  Serial.println("A = Left");
  Serial.println("S = Backward");
  Serial.println("D = Right");
  Serial.println("X = Stop");
}

void setDirection(const int direction[]) {
  for (int i = 0; i < 4; i++) {
    currentDirection[i] = direction[i];
    digitalWrite(dirPins[i], direction[i]);
  }

  delay(5);
  moving = true;
}

void stopRobot() {
  moving = false;

  for (int i = 0; i < 4; i++) {
    digitalWrite(stepPins[i], LOW);
  }

  Serial.println("Robot Stopped");
}

void moveRobot() {
  if (!moving) return;

  // Generate simultaneous STEP pulses
  for (int i = 0; i < 4; i++) {
    digitalWrite(stepPins[i], HIGH);
  }

  delayMicroseconds(pulseWidth);

  for (int i = 0; i < 4; i++) {
    digitalWrite(stepPins[i], LOW);
  }

  delayMicroseconds(stepDelay);
}

void loop() {
  if (Serial.available()) {
    char command = Serial.read();

    switch (command) {
      case 'w':
      case 'W':
        setDirection(forwardDir);
        Serial.println("Moving Forward");
        break;

      case 'a':
      case 'A':
        setDirection(leftDir);
        Serial.println("Moving Left");
        break;

      case 's':
      case 'S':
        setDirection(backwardDir);
        Serial.println("Moving Backward");
        break;

      case 'd':
      case 'D':
        setDirection(rightDir);
        Serial.println("Moving Right");
        break;

      case 'x':
      case 'X':
        stopRobot();
        break;
    }
  }

  moveRobot();
}
