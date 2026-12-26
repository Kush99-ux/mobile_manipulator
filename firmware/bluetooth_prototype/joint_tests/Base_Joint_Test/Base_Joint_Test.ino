#include <SoftwareSerial.h>
#include <Servo.h>
// HC-05 Bluetooth
// HC-05 TXD -> Arduino D2
// HC-05 RXD -> Arduino D4 (voltage divider)
SoftwareSerial Bluetooth(2, 4);
Servo baseServo;
#define BASE_PIN 3
void setup() {
   Serial.begin(9600);
   // HC-05 data mode baud rate
   Bluetooth.begin(9600);
   baseServo.attach(BASE_PIN);
   baseServo.write(45);
   delay(1000);
   Serial.println("BASE SERVO BLUETOOTH CONTROL");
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
            baseServo.write(0);
            Serial.println("Base: 0 degrees");
            Bluetooth.println("Base: 0 degrees");
            break;
         case '1':
            baseServo.write(45);
            Serial.println("Base: 45 degrees");
            Bluetooth.println("Base: 45 degrees");
            break;
         case '2':
            baseServo.write(90);
            Serial.println("Base: 90 degrees");
            Bluetooth.println("Base: 90 degrees");
            break;
         default:
            break;
      }
   }
}
