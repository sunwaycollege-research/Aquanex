
#define STEP_PIN 2
#define DIR_PIN  3

const unsigned int pulseDelay = 4000;

bool motorRunning = false;

// Change these if the physical directions are reversed
#define CLOCKWISE HIGH
#define ANTICLOCKWISE LOW

void setup() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);

  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, CLOCKWISE);

  Serial.begin(9600);

  Serial.println("===== OMNI WHEEL MOTOR CONTROL =====");
  Serial.println("w = Clockwise");
  Serial.println("s = Anticlockwise");
  Serial.println("x = Stop");
  Serial.println("====================================");
  Serial.println("Motor Ready!");
}

void loop() {

  // Read commands from Serial Monitor
  if (Serial.available() > 0) {

    char command = Serial.read();

    if (command == 'w' || command == 'W') {

      digitalWrite(STEP_PIN, LOW);
      digitalWrite(DIR_PIN, CLOCKWISE);

      delay(20);

      motorRunning = true;

      Serial.println("Motor rotating CLOCKWISE");
    }

    else if (command == 's' || command == 'S') {

      digitalWrite(STEP_PIN, LOW);
      digitalWrite(DIR_PIN, ANTICLOCKWISE);

      delay(20);

      motorRunning = true;

      Serial.println("Motor rotating ANTICLOCKWISE");
    }

    else if (command == 'x' || command == 'X') {

      motorRunning = false;
      digitalWrite(STEP_PIN, LOW);

      Serial.println("Motor STOPPED");
    }
  }

  // Generate STEP pulses
  if (motorRunning) {

    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(5);

    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(pulseDelay - 5);
  }
}
