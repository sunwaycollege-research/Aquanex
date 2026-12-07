
#define STEP_PIN 2
#define DIR_PIN  3

bool motorRunning = true;
bool motorDirection = HIGH;

const int pulseDelay = 4000; // Microseconds

void setup() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);

  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, motorDirection);

  Serial.begin(9600);

  Serial.println("DM542 Stepper Motor Test");
  Serial.println("Motor running...");
  Serial.println("Enter s = Stop");
  Serial.println("Enter r = Run");
  Serial.println("Enter d = Change direction");
}

void loop() {

  // Read Serial Monitor commands
  if (Serial.available()) {
    char command = Serial.read();

    if (command == 's' || command == 'S') {
      motorRunning = false;
      Serial.println("Motor stopped");
    }

    else if (command == 'r' || command == 'R') {
      motorRunning = true;
      Serial.println("Motor running");
    }

    else if (command == 'd' || command == 'D') {
      motorDirection = !motorDirection;
      digitalWrite(DIR_PIN, motorDirection);
      Serial.println("Direction changed");
      delay(10);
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
