#include <Servo.h>
#include <SoftwareSerial.h>

// HC-05: Arduino RX = D10, TX = D11
SoftwareSerial Bluetooth(10, 11);

Servo shoulderServo;
Servo elbowServo;
Servo wristServo;
Servo gripperServo;

const int SHOULDER_PIN = 3;
const int ELBOW_PIN = 5;
const int WRIST_PIN = 6;
const int GRIPPER_PIN = 8;

int shoulderPos = 90;
int elbowPos = 0;
int wristPos = 0;
int gripperPos = 0;

const int moveDelay = 20;

void moveSlowly(Servo &servo, int &currentPos, int targetPos) {
  if (targetPos > currentPos) {
    for (int angle = currentPos; angle <= targetPos; angle++) {
      servo.write(angle);
      delay(moveDelay);
    }
  } else {
    for (int angle = currentPos; angle >= targetPos; angle--) {
      servo.write(angle);
      delay(moveDelay);
    }
  }

  currentPos = targetPos;
}

void setup() {
  Serial.begin(9600);
  Bluetooth.begin(9600);

  shoulderServo.attach(SHOULDER_PIN);
  elbowServo.attach(ELBOW_PIN);
  wristServo.attach(WRIST_PIN);
  gripperServo.attach(GRIPPER_PIN);

  shoulderServo.write(shoulderPos);
  elbowServo.write(elbowPos);
  wristServo.write(wristPos);
  gripperServo.write(gripperPos);

  Bluetooth.println("ROBOT ARM READY");
  Bluetooth.println("S0-S45: Shoulder");
  Bluetooth.println("E0-E180: Elbow");
  Bluetooth.println("W0-W180: Wrist");
  Bluetooth.println("G0-G180: Gripper");
}

void loop() {
  if (Bluetooth.available()) {
    char command = Bluetooth.read();
    int angle = Bluetooth.parseInt();

    switch (command) {
      case 'S':
      case 's':
        if (angle >= 90 && angle <= 150) {
          moveSlowly(shoulderServo, shoulderPos, angle);
          Bluetooth.println("Shoulder moved");
        }
        break;

      case 'E':
      case 'e':
        if (angle >= 0 && angle <= 180) {
          moveSlowly(elbowServo, elbowPos, angle);
          Bluetooth.println("Elbow moved");
        }
        break;

      case 'W':
      case 'w':
        if (angle >= 0 && angle <= 180) {
          moveSlowly(wristServo, wristPos, angle);
          Bluetooth.println("Wrist moved");
        }
        break;

      case 'G':
      case 'g':
        if (angle >= 0 && angle <= 180) {
          moveSlowly(gripperServo, gripperPos, angle);
          Bluetooth.println("Gripper moved");
        }
        break;
    }
  }
}