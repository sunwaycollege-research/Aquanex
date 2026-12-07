void setup() {
  Serial.begin(9600);
}

void loop() {
  if (Serial.available()) {
    char command = Serial.read();

    if (command == 'F') {
      Serial.println("FORWARD");
    }

    if (command == 'B') {
      Serial.println("BACKWARD");
    }

    if (command == 'L') {
      Serial.println("LEFT");
    }

    if (command == 'R') {
      Serial.println("RIGHT");
    }

    if (command == 'S') {
      Serial.println("STOP");
    }
  }
}