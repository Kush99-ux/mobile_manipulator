#include <SoftwareSerial.h>
#include <Servo.h>
// HC-05 Bluetooth
// HC-05 TXD -> Arduino D2
// HC-05 RXD -> Arduino D4 (voltage divider)
SoftwareSerial Bluetooth(2, 4);
Servo shoulderServo;
#define SHOULDER_PIN 5
void setup() {
  Serial.begin(9600);
  Bluetooth.begin(9600);
  shoulderServo.attach(SHOULDER_PIN);
  shoulderServo.write(45);
  delay(1000);
  Serial.println("SHOULDER SERVO BLUETOOTH CONTROL");
  Serial.println("Send through Bluetooth:");
  Serial.println("0 = 0 degrees");
  Serial.println("1 = 45 degrees");
  Serial.println("2 = 90 degrees");
}
void loop() {
  if (Bluetooth.available() > 0) {
    char command = Bluetooth.read();
    switch (command) {
      case '0':
        shoulderServo.write(0);
        Serial.println("Shoulder: 0 degrees");
        Bluetooth.println("Shoulder: 0 degrees");
        break;
      case '1':
        shoulderServo.write(45);
        Serial.println("Shoulder: 45 degrees");
        Bluetooth.println("Shoulder: 45 degrees");
        break;
      case '2':
        shoulderServo.write(90);
        Serial.println("Shoulder: 90 degrees");
        Bluetooth.println("Shoulder: 90 degrees");
        break;
      default:
        break;
    }
  }
}
